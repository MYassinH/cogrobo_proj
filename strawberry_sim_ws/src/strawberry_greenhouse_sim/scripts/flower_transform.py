#!/usr/bin/env python3
"""Turn a camera pose or selected world-frame flower into robot-frame geometry.

Input PoseStamped is T_c_f: its origin is the flower surface centre and its
local +Z is the outward surface normal. Selected vision targets preserve their
actual last_seen timestamp. Every TF lookup uses that observation timestamp.
"""

from collections import deque
import math

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from std_msgs.msg import Float64
from strawberry_vision_msgs.msg import FlowerDetection
from tf2_ros import Buffer, TransformException, TransformListener

from flower_geometry import (Transform, approach_point, compose,
                             distances_ee_to_flower, inverse)
from flower_target import selected_target


def from_tf(message):
    t, q = message.transform.translation, message.transform.rotation
    return Transform((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))


def from_pose(message):
    p, q = message.position, message.orientation
    return Transform((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


def pose_message(transform, frame, stamp):
    result = PoseStamped()
    result.header.frame_id, result.header.stamp = frame, stamp
    result.pose.position.x, result.pose.position.y, result.pose.position.z = transform.translation
    (result.pose.orientation.x, result.pose.orientation.y,
     result.pose.orientation.z, result.pose.orientation.w) = transform.rotation
    return result


class FlowerTransform(Node):
    def __init__(self):
        super().__init__("strawberry_flower_transform")
        self.declare_parameter("camera_frame", "head_front_camera_color_optical_frame")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("ee_frame", "arm_tool_link")
        self.declare_parameter("fixed_frame", "odom")
        self.declare_parameter("input_mode", "camera")
        self.declare_parameter("standoff_m", 0.15)
        self.declare_parameter("max_observation_age_sec", 1.0)
        self.camera_frame = self.get_parameter("camera_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.ee_frame = self.get_parameter("ee_frame").value
        self.fixed_frame = self.get_parameter("fixed_frame").value
        self.input_mode = self.get_parameter("input_mode").value
        if self.input_mode not in ("camera", "selected"):
            raise ValueError("input_mode must be camera or selected")
        self.standoff_m = float(self.get_parameter("standoff_m").value)
        self.max_age = float(self.get_parameter("max_observation_age_sec").value)
        if not 0.0 <= self.standoff_m <= 0.5 or not 0.0 < self.max_age <= 10.0:
            raise ValueError("Invalid standoff or observation age parameter")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.base_publisher = self.create_publisher(PoseStamped, "/strawberry/flower_pose_base", 10)
        self.ee_publisher = self.create_publisher(PoseStamped, "/strawberry/flower_pose_ee", 10)
        self.fixed_publisher = self.create_publisher(PoseStamped, "/strawberry/flower_pose_fixed", 10)
        self.point_publisher = self.create_publisher(
            PointStamped, "/strawberry/flower_approach_point", 10)
        self.legacy_fixed_publisher = self.create_publisher(
            PoseStamped, "/strawberry/flower_pose_odom", 10) if self.fixed_frame == "odom" else None
        self.legacy_point_publisher = self.create_publisher(
            PointStamped, "/strawberry/flower_approach_point_odom", 10) if self.fixed_frame == "odom" else None
        self.distance_publisher = self.create_publisher(Float64, "/strawberry/flower_distance_m", 10)
        self.axial_publisher = self.create_publisher(Float64, "/strawberry/flower_axial_standoff_m", 10)
        self.lateral_publisher = self.create_publisher(Float64, "/strawberry/flower_lateral_error_m", 10)
        self.pending = deque(maxlen=20)
        if self.input_mode == "selected":
            self.create_subscription(FlowerDetection, "/flower_vision/selected_target", self.on_selected, 10)
        else:
            self.create_subscription(PoseStamped, "/strawberry/flower_pose_camera", self.on_flower, 10)
        self.create_timer(0.05, self.process_queue)

    def on_selected(self, message):
        try:
            contact, point, stamp = selected_target(
                message, self.fixed_frame, self.standoff_m,
                self.get_clock().now().nanoseconds / 1e9, self.max_age)
        except ValueError as error:
            self.pending.clear()
            self.get_logger().warn(str(error), throttle_duration_sec=5.0)
            return
        pose = pose_message(contact, self.fixed_frame, stamp.to_msg())
        self.pending.clear()  # Only the latest selection may produce diagnostics.
        self.pending.append((pose, point))

    def on_flower(self, message):
        if message.header.frame_id != self.camera_frame:
            self.get_logger().warn(
                f"Flower pose frame must be {self.camera_frame}; got {message.header.frame_id}",
                throttle_duration_sec=5.0)
            return
        stamp = Time.from_msg(message.header.stamp)
        age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) / 1e9
        if stamp.nanoseconds == 0 or not math.isfinite(age) or age < -0.1 or age > self.max_age:
            self.get_logger().warn("Rejected unstamped or stale flower pose", throttle_duration_sec=5.0)
            return
        self.pending.append((message, None))

    def process_queue(self):
        if not self.pending:
            return
        message, selected_point = self.pending[0]
        stamp = Time.from_msg(message.header.stamp)
        age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) / 1e9
        if age > self.max_age or age < -0.1:
            self.pending.popleft()
            self.get_logger().warn("Dropped stale flower pose while waiting for TF",
                                   throttle_duration_sec=5.0)
            return
        try:
            source_from_flower = from_pose(message.pose)
            source_from_base = from_tf(self.tf_buffer.lookup_transform(
                message.header.frame_id, self.base_frame, stamp))
            base_from_ee = from_tf(self.tf_buffer.lookup_transform(
                self.base_frame, self.ee_frame, stamp))
            fixed_from_base = from_tf(self.tf_buffer.lookup_transform(
                self.fixed_frame, self.base_frame, stamp))
            source_from_ee = compose(source_from_base, base_from_ee)
            ee_from_flower = compose(inverse(source_from_ee), source_from_flower)
            base_from_flower = compose(inverse(source_from_base), source_from_flower)
            fixed_from_flower = compose(fixed_from_base, base_from_flower)
            euclidean, axial, lateral = distances_ee_to_flower(ee_from_flower)
            point = selected_point if selected_point is not None else approach_point(fixed_from_flower, self.standoff_m)
        except TransformException:
            # Camera frames can arrive before joint-state TF for the same time.
            # Retry this observation until TF catches up or the age limit passes.
            return
        except ValueError as error:
            self.pending.popleft()
            self.get_logger().warn(f"Invalid flower pose or TF: {error}", throttle_duration_sec=5.0)
            return

        self.pending.popleft()
        self.base_publisher.publish(pose_message(base_from_flower, self.base_frame, message.header.stamp))
        self.ee_publisher.publish(pose_message(ee_from_flower, self.ee_frame, message.header.stamp))
        fixed_pose = pose_message(fixed_from_flower, self.fixed_frame, message.header.stamp)
        self.fixed_publisher.publish(fixed_pose)
        approach = PointStamped()
        approach.header.frame_id, approach.header.stamp = self.fixed_frame, message.header.stamp
        approach.point.x, approach.point.y, approach.point.z = point
        self.point_publisher.publish(approach)
        if self.legacy_fixed_publisher is not None:
            self.legacy_fixed_publisher.publish(fixed_pose)
            self.legacy_point_publisher.publish(approach)
        self.distance_publisher.publish(Float64(data=euclidean))
        self.axial_publisher.publish(Float64(data=axial))
        self.lateral_publisher.publish(Float64(data=lateral))


def main():
    rclpy.init()
    node = FlowerTransform()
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
