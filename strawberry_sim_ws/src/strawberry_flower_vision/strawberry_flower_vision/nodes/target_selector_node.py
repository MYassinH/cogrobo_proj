"""Rank tracked flowers and publish the one to approach (shared-autonomy target).

Subscribes:
    /flower_vision/flowers      FlowerDetectionArray   tracked flowers
    /flower_vision/select_id    std_msgs/Int32         operator choice (-1 = back to auto)
Publishes:
    /flower_vision/ranked           FlowerDetectionArray   flowers sorted by suitability score
    /flower_vision/selected_target  FlowerDetection        the current target (not sent if none)
    /flower_vision/selected_markers MarkerArray            highlighted target
    Optional debug TF (publish_tf:=true): selected_flower, selected_flower_standoff

Reachability: when MoveIt is running, the node asks ``/compute_ik`` whether
``ik_link`` can reach each candidate's standoff while preserving the current
tool orientation. Optional normal mode aligns the configured pointing axis.
TIAGo's ``arm_tool_link`` points along its +X axis
(``arm_tool_joint`` in tiago_description), so ``tool_axis`` defaults to "x".
"""

import numpy as np
import time
import json
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK
from rclpy.node import Node
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener
from visualization_msgs.msg import MarkerArray

from strawberry_vision_msgs.msg import FlowerDetection, FlowerDetectionArray

from ..geometry import apply_transform, rotate
from ..ros_utils import (lookup_matrix, matrix_to_pose, matrix_to_transform_stamped, pose_to_matrix)
from ..selection import SelectionWeights, suitability
from .flower_perception_node import flower_markers


def tool_orientation(approach, tool_axis="x", up=(0.0, 0.0, 1.0)):
    """Rotation whose `tool_axis` column is the approach direction."""
    a = np.asarray(approach, float)
    a /= np.linalg.norm(a)
    side = np.cross(up, a)
    if np.linalg.norm(side) < 1e-6:
        side = np.cross((1.0, 0.0, 0.0), a)
    side /= np.linalg.norm(side)
    third = np.cross(a, side)
    axes = {"x": (a, side, third), "y": (third, a, side), "z": (side, third, a)}[tool_axis]
    return np.column_stack(axes)


class TargetSelectorNode(Node):
    def __init__(self):
        super().__init__("flower_target_selector")
        p = self.declare_parameter
        self.input_topic = p("input_topic", "/flower_vision/flowers").value
        self.publish_tf = bool(p("publish_tf", False).value)
        self.mode = p("selection_mode", "auto").value              # "auto" or "manual"
        self.robot_frame = p("robot_frame", "base_footprint").value
        self.eligible = set(p("eligible_stages", ["open"]).value)
        self.min_hits = int(p("min_hits", 3).value)
        self.max_blocking = int(p("max_blocking_points", 40).value)
        self.switch_margin = float(p("switch_margin", 0.1).value)
        self.max_age = float(p("max_age_s", 30.0).value)
        self.check_reach = bool(p("check_reachability", True).value)
        self.ik_service = p("ik_service", "/compute_ik").value
        self.ik_group = p("ik_group", "arm").value
        self.ik_link = p("ik_link", "arm_tool_link").value
        self.tool_axis = p("tool_axis", "x").value
        self.orientation_mode = p("ik_orientation_mode", "current").value
        if self.orientation_mode not in ("current", "normal"):
            raise ValueError("ik_orientation_mode must be current or normal")
        self.ik_timeout = float(p("ik_timeout_s", 0.5).value)
        self.ik_recheck = float(p("ik_recheck_distance", 0.05).value)
        self.ik_max_per_cycle = int(p("ik_max_requests_per_cycle", 3).value)
        self.ik_cache_ttl = float(p("ik_cache_ttl_s", 2.0).value)
        self.weights = SelectionWeights(**{k: float(p(f"weights.{k}", v).value)
                                           for k, v in vars(SelectionWeights()).items()})

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.pub_ranked = self.create_publisher(FlowerDetectionArray, "/flower_vision/ranked", 10)
        self.pub_selected = self.create_publisher(FlowerDetection, "/flower_vision/selected_target", 10)
        self.pub_selected_id = self.create_publisher(Int32, "/flower_vision/selected_id", 10)
        self.pub_mode = self.create_publisher(String, "/flower_vision/selection_mode", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "/flower_vision/selected_markers", 10)
        self.create_subscription(FlowerDetectionArray, self.input_topic, self.on_flowers, 10)
        self.create_subscription(Int32, "/flower_vision/select_id", self.on_select, 10)
        self.locked_id = None
        self.create_subscription(String, "/strawberry/flower_motion_state", self.on_motion, 10)

        self.ik_client = self.create_client(GetPositionIK, self.ik_service) if self.check_reach else None
        self.reach_cache = {}          # id -> (position at check, bool)
        self.pending = set()
        self.selected_id = None
        self.manual_id = None
        self.latest = None
        self.reach_context = None
        self.create_timer(1.0, self.request_reachability)
        self.get_logger().info(f"Target selector: mode={self.mode}, reachability={'on' if self.check_reach else 'off'}")

    def on_select(self, msg):
        if msg.data < 0:
            self.manual_id = None
            self.get_logger().info("Operator selection cleared")
        else:
            self.manual_id = int(msg.data)
            self.get_logger().info(f"Operator selected flower {self.manual_id}")

    def on_motion(self, message):
        try:
            state = json.loads(message.data)
            target = state.get("target")
            self.locked_id = target["id"] if target else None
        except (ValueError, TypeError, KeyError):
            return

    def on_flowers(self, msg):
        self.latest = msg
        robot, _ = lookup_matrix(self.tf_buffer, msg.header.frame_id, self.robot_frame,
                                 rclpy.time.Time(), 0.05)
        robot_pos = robot[:3, 3] if robot is not None else None
        tool, _ = lookup_matrix(self.tf_buffer, self.robot_frame, self.ik_link,
                                 rclpy.time.Time(), 0.05)
        context = None if robot is None or tool is None else (robot.copy(), tool[:3, :3].copy())
        if (context is None or self.reach_context is None
                or np.linalg.norm(context[0][:3, 3] - self.reach_context[0][:3, 3]) > 0.02
                or np.linalg.norm(context[0][:3, :3] - self.reach_context[0][:3, :3]) > 0.05
                or np.linalg.norm(context[1] - self.reach_context[1]) > 0.05):
            self.reach_cache.clear()
            # Requests already in flight are ignored if their context has changed.
            self.reach_context = context
        now_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        ranked = []
        for f in msg.flowers:
            if f.hits < self.min_hits or now_s - f.last_seen > self.max_age:
                continue
            pos = np.array([f.contact_pose.position.x, f.contact_pose.position.y, f.contact_pose.position.z])
            normal = -np.array([f.approach_direction.x, f.approach_direction.y, f.approach_direction.z])
            if robot_pos is not None:
                to_robot = robot_pos + np.array([0, 0, 0.9]) - pos   # roughly arm height
                distance = float(np.linalg.norm((pos - robot_pos)[:2]))
                facing = float(np.dot(normal, to_robot) / (np.linalg.norm(to_robot) + 1e-9))
            else:
                distance, facing = float(f.distance_to_camera), 0.0
            s = f.standoff_pose.position
            reach = self.cached_reach(f.id, np.array([s.x, s.y, s.z]))
            score, _ = suitability(f.pose_quality, f.confidence, distance, facing, f.blocking_points,
                                   reach, self.weights)
            if f.stage not in self.eligible or f.blocking_points > self.max_blocking:
                score *= 0.1
            f.score = float(score)
            f.reachable = (FlowerDetection.REACHABLE_UNKNOWN if reach is None else
                           FlowerDetection.REACHABLE_YES if reach else FlowerDetection.REACHABLE_NO)
            ranked.append(f)
        ranked.sort(key=lambda f: f.score, reverse=True)
        out = FlowerDetectionArray(header=msg.header, camera_frame=msg.camera_frame, flowers=ranked)
        self.pub_ranked.publish(out)

        target = self.choose(ranked)
        self.selected_id = target.id if target is not None else None
        self.pub_selected_id.publish(Int32(data=self.selected_id if target is not None else -1))
        self.pub_mode.publish(String(data="manual" if self.manual_id is not None or self.mode == "manual" else "auto"))
        self.pub_markers.publish(flower_markers([target] if target else [], msg.header,
                                                namespace="selected", highlight_id=self.selected_id))
        if target is None:
            return
        self.pub_selected.publish(target)
        if not self.publish_tf:
            return
        contact = pose_to_matrix(target.contact_pose)
        standoff = pose_to_matrix(target.standoff_pose)
        self.tf_broadcaster.sendTransform([
            matrix_to_transform_stamped(contact, msg.header.frame_id, "selected_flower", msg.header.stamp),
            matrix_to_transform_stamped(standoff, msg.header.frame_id, "selected_flower_standoff", msg.header.stamp),
        ])

    def choose(self, ranked):
        eligible = [f for f in ranked if f.stage in self.eligible
                    and f.blocking_points <= self.max_blocking
                    and f.reachable != FlowerDetection.REACHABLE_NO]
        by_id = {f.id: f for f in eligible}
        if self.manual_id is not None:
            if self.manual_id in by_id:
                return by_id[self.manual_id]
            if self.manual_id != self.locked_id:
                self.get_logger().warn(f"Selected flower {self.manual_id} is unavailable, obstructed or unreachable", throttle_duration_sec=5.0)
            return None
        if self.mode == "manual" or not eligible:
            return None
        best = eligible[0]
        current = by_id.get(self.selected_id)
        # Hysteresis: keep the current target unless another is clearly better.
        if current is not None and best.score < current.score + self.switch_margin:
            return current
        return best

    # ------------------------------------------------------------------ reachability
    def cached_reach(self, flower_id, pos):
        entry = self.reach_cache.get(flower_id)
        if entry is None or np.linalg.norm(entry[0] - pos) > self.ik_recheck or time.monotonic() - entry[2] > self.ik_cache_ttl:
            return None
        return entry[1]

    def request_reachability(self):
        if not self.check_reach or self.latest is None or not self.ik_client.service_is_ready():
            return
        frame = self.latest.header.frame_id
        to_base, _ = lookup_matrix(self.tf_buffer, self.robot_frame, frame, rclpy.time.Time(), 0.05)
        if to_base is None:
            return
        current_tool, _ = lookup_matrix(self.tf_buffer, self.robot_frame, self.ik_link,
                                        rclpy.time.Time(), 0.05)
        if self.orientation_mode == "current" and current_tool is None:
            return
        sent = 0
        for f in self.latest.flowers:
            if sent >= self.ik_max_per_cycle:
                break
            pos = np.array([f.standoff_pose.position.x, f.standoff_pose.position.y, f.standoff_pose.position.z])
            if f.id in self.pending or self.cached_reach(f.id, pos) is not None:
                continue
            standoff = pose_to_matrix(f.standoff_pose)[:3, 3]
            approach = np.array([f.approach_direction.x, f.approach_direction.y, f.approach_direction.z])
            target = np.eye(4)
            target[:3, :3] = (current_tool[:3, :3] if self.orientation_mode == "current"
                              else tool_orientation(rotate(to_base, approach)[0], self.tool_axis))
            target[:3, 3] = apply_transform(to_base, standoff)[0]
            req = GetPositionIK.Request()
            req.ik_request.group_name = self.ik_group
            req.ik_request.ik_link_name = self.ik_link
            req.ik_request.avoid_collisions = True
            req.ik_request.robot_state.is_diff = True
            req.ik_request.timeout.sec = int(self.ik_timeout)
            req.ik_request.timeout.nanosec = int((self.ik_timeout % 1) * 1e9)
            req.ik_request.pose_stamped = PoseStamped()
            req.ik_request.pose_stamped.header.frame_id = self.robot_frame
            req.ik_request.pose_stamped.pose = matrix_to_pose(target)
            self.pending.add(f.id)
            future = self.ik_client.call_async(req)
            context = self.reach_context
            future.add_done_callback(lambda fut, fid=f.id, p=pos.copy(), ctx=context: self.on_ik(fut, fid, p, ctx))
            sent += 1

    def on_ik(self, future, flower_id, pos, context):
        self.pending.discard(flower_id)
        if context is not self.reach_context or context is None:
            return
        try:
            result = future.result()
        except Exception as error:  # service died
            self.get_logger().warn(f"IK call failed: {error}", throttle_duration_sec=10.0)
            return
        ok = result is not None and result.error_code.val == 1
        self.reach_cache[flower_id] = (pos, ok, time.monotonic())


def main(args=None):
    rclpy.init(args=args)
    node = TargetSelectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
