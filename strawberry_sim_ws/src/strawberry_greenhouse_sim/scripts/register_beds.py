#!/usr/bin/env python3
"""Add the two raised beds to MoveIt's collision scene."""

import math
import copy
import sys
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from tf2_ros import Buffer, TransformException, TransformListener

from flower_geometry import Transform, compose


def bed_object(name, world_y, start_x, start_y, start_yaw):
    # Odom starts at TIAGo's Gazebo placement pose and then stays fixed as it drives.
    dx, dy = 2.5 - start_x, world_y - start_y
    obj = CollisionObject()
    obj.header.frame_id = "odom"
    obj.pose.orientation.w = 1.0
    obj.id = f"strawberry_{name}_raised_bed"
    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    # One millimetre of conservative padding on each face bounds the
    # half-millimetre localization equivalence used for confirmed scene reuse.
    box.dimensions = [8.302, 0.852, 0.342]
    obj.primitives.append(box)
    pose = Pose()
    pose.position.x = math.cos(start_yaw) * dx + math.sin(start_yaw) * dy
    pose.position.y = -math.sin(start_yaw) * dx + math.cos(start_yaw) * dy
    pose.position.z = 0.17
    pose.orientation.z = -math.sin(start_yaw / 2.0)
    pose.orientation.w = math.cos(start_yaw / 2.0)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD
    return obj


def localized_bed_object(name, world_y, odom_from_world):
    """Re-express the fixed Gazebo bed in MoveIt's odom planning frame."""
    obj = bed_object(name, world_y, 0.0, 0.0, 0.0)
    bed = compose(odom_from_world, Transform((2.5, world_y, 0.17), (0.0, 0.0, 0.0, 1.0)))
    pose = obj.primitive_poses[0]
    pose.position.x, pose.position.y, pose.position.z = bed.translation
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = bed.rotation
    return obj


def same_bed_geometry(first, second):
    """Reuse only acknowledged boxes, within their conservative padding.

    Bound the displacement of every corner, including quaternion rotation;
    timestamps alone do not change geometry. Unknown shapes always need an ack.
    """
    if first is None or second is None:
        return False
    a, b = first.scene.world.collision_objects, second.scene.world.collision_objects
    if len(a) != 2 or len(b) != 2:
        return False
    def vector(p):
        return (p.x, p.y, p.z)
    def rotation(q):
        return (q.x, q.y, q.z, q.w)
    for x, y in zip(a, b):
        if (x.id != y.id or x.header.frame_id != y.header.frame_id or
                x.operation != CollisionObject.ADD or y.operation != CollisionObject.ADD or
                x.meshes or y.meshes or x.planes or y.planes or
                len(x.primitives) != 1 or len(y.primitives) != 1 or
                len(x.primitive_poses) != 1 or len(y.primitive_poses) != 1 or
                x.primitives[0].type != SolidPrimitive.BOX or
                x.primitives != y.primitives or x.pose != y.pose):
            return False
        xp, yp = x.primitive_poses[0], y.primitive_poses[0]
        qx, qy = rotation(xp.orientation), rotation(yp.orientation)
        if any(abs(math.hypot(*q)-1.) > 1e-8 for q in (qx,qy)):
            return False
        chord = min(math.dist(qx,qy), math.dist(qx,[-v for v in qy]))
        radius = .5*math.hypot(*x.primitives[0].dimensions)
        # Quaternion chord bounds rotation displacement by 2*chord*radius.
        displacement = math.dist(vector(xp.position),vector(yp.position))+2*chord*radius
        if not math.isfinite(displacement) or displacement > .0005:
            return False
    return True


class SceneUpdate:
    """Retry a missing scene-service reply before the existing readiness lease expires."""
    EXPIRED = "expired"

    def __init__(self, client, timeout=.2, confirmed=None):
        self.client, self.timeout = client, timeout
        self.future = None
        self.started = 0.
        self.confirmed = copy.deepcopy(confirmed)
        self.request = None

    def matches(self, request):
        return self.future is None and same_bed_geometry(self.confirmed, request)

    def start(self, request, now):
        if self.future is not None:
            raise RuntimeError("A scene update is already pending")
        self.request = copy.deepcopy(request)
        self.future = self.client.call_async(request)
        self.started = now

    def poll(self, now):
        if self.future is None:
            return None
        if not self.future.done():
            if now-self.started <= self.timeout:
                return None
            expired, self.future = self.future, None
            self.client.remove_pending_request(expired)
            expired.cancel()
            self.confirmed = None
            return self.EXPIRED
        future, self.future = self.future, None
        try:
            response = future.result()
            success = response is not None and response.success
            self.confirmed = self.request if success else None
            return success
        except Exception:
            self.confirmed = None
            return False


def main():
    args = rclpy.utilities.remove_ros_args(args=sys.argv)
    localized = "--localized" in args
    args = [arg for arg in args if arg != "--localized"]
    if len(args) != 4:
        print("usage: register_beds.py START_X START_Y START_YAW [--localized]", file=sys.stderr)
        return 2
    start_x, start_y, start_yaw = map(float, args[1:])
    rclpy.init()
    node = rclpy.create_node("strawberry_register_beds")
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    ready = node.create_publisher(Bool, "/strawberry/flower_scene_ready", 10)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    odom_ready = [False]

    def on_odometry(_message):
        odom_ready[0] = True

    subscription = node.create_subscription(
        Odometry, "/mobile_base_controller/odom", on_odometry, qos_profile_sensor_data
    )
    try:
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline and rclpy.ok():
            if client.wait_for_service(timeout_sec=1.0):
                break
        else:
            node.get_logger().error("MoveIt planning scene service did not become ready")
            return 1
        while not odom_ready[0] and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)
        if not odom_ready[0]:
            node.get_logger().error("TIAGo odometry did not become ready")
            return 1
        def scene_request():
            request = ApplyPlanningScene.Request()
            request.scene.is_diff = True
            if localized:
                message = buffer.lookup_transform("odom", "gazebo_world", Time())
                stamp = Time.from_msg(message.header.stamp)
                age = (node.get_clock().now().nanoseconds - stamp.nanoseconds) / 1e9
                if stamp.nanoseconds == 0 or not -0.1 <= age <= .5:
                    raise ValueError("Gazebo localization is stale")
                p, q = message.transform.translation, message.transform.rotation
                transform = Transform((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
                request.scene.world.collision_objects = [
                    localized_bed_object("left", 1.55, transform),
                    localized_bed_object("right", -1.55, transform)]
            else:
                request.scene.world.collision_objects = [
                    bed_object("left", 1.55, start_x, start_y, start_yaw),
                    bed_object("right", -1.55, start_x, start_y, start_yaw)]
            return request
        # MoveIt's service can become ready before robot_state_publisher has
        # connected odom to its base_footprint planning frame.
        confirmed_request = None
        def apply_scene():
            nonlocal confirmed_request
            try:
                request = scene_request()
            except (TransformException, ValueError):
                rclpy.spin_once(node, timeout_sec=0.1)
                return False
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            success = future.done() and future.result() is not None and future.result().success
            if success:
                confirmed_request = request
            return success

        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline and rclpy.ok():
            if apply_scene():
                break
            # Keep TF and /clock flowing while waiting for startup services.
            retry_at = time.monotonic() + 2.0
            while time.monotonic() < retry_at and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
        else:
            node.get_logger().error("MoveIt did not accept raised bed collision boxes")
            return 1
        node.get_logger().info("Registered both raised beds in MoveIt's odom collision scene" +
                               ("; following gazebo_world corrections at 2 Hz" if localized else ""))
        if localized:
            ready.publish(Bool(data=True))
            update = SceneUpdate(client, confirmed=confirmed_request)
            next_update = 0.0
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
                if update.future is not None:
                    result = update.poll(time.monotonic())
                    if result is None:
                        continue
                    if result == SceneUpdate.EXPIRED:
                        # Do not claim success for an unanswered request. Retry
                        # promptly; consumers retain their original 1 s watchdog.
                        next_update = 0.0
                        node.get_logger().warn("Scene application reply expired; retrying fresh bed positions",
                                               throttle_duration_sec=5.0)
                    else:
                        if not result:
                            node.get_logger().error("MoveIt rejected the corrected raised-bed positions")
                        ready.publish(Bool(data=result))
                if time.monotonic() < next_update:
                    continue
                next_update = time.monotonic() + .5
                try:
                    request = scene_request()  # Still requires fresh localization.
                    if update.matches(request):
                        ready.publish(Bool(data=True))
                    else:
                        update.start(request, time.monotonic())
                except (TransformException, ValueError) as error:
                    ready.publish(Bool(data=False))
                    node.get_logger().warn(f"Cannot update raised beds: {error}", throttle_duration_sec=5.0)
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
