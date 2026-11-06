#!/usr/bin/env python3
"""Slow position-only Servo approach to a flower-normal standoff point.

Vision supplies a selected target in gazebo_world; legacy camera mode uses the
flower transform node. This node commands only
translation and keeps the tool's current orientation. A separate calibration
is required before automatically aligning a specific pollination tool axis.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, TwistStamped
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from std_msgs.msg import Bool, Int8, Int32
from strawberry_vision_msgs.msg import FlowerDetection
from tf2_ros import Buffer, TransformException, TransformListener

from flower_geometry import rotate
from flower_transform import from_tf
from flower_target import selected_target


class FlowerApproachController(Node):
    def __init__(self):
        super().__init__("strawberry_flower_approach_controller")
        self.declare_parameter("fixed_frame", "odom")
        self.declare_parameter("input_mode", "camera")
        self.declare_parameter("standoff_m", 0.15)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("ee_frame", "arm_tool_link")
        self.declare_parameter("max_target_age_sec", 0.5)
        self.declare_parameter("max_start_error_m", 0.25)
        self.declare_parameter("max_target_jump_m", 0.05)
        self.declare_parameter("position_tolerance_m", 0.01)
        self.declare_parameter("gain_per_sec", 0.8)
        self.declare_parameter("max_speed_mps", 0.03)
        self.fixed_frame = self.get_parameter("fixed_frame").value
        self.input_mode = self.get_parameter("input_mode").value
        if self.input_mode not in ("camera", "selected"):
            raise ValueError("input_mode must be camera or selected")
        self.standoff_m = float(self.get_parameter("standoff_m").value)
        self.base_frame = self.get_parameter("base_frame").value
        self.ee_frame = self.get_parameter("ee_frame").value
        self.max_age = float(self.get_parameter("max_target_age_sec").value)
        self.max_start_error = float(self.get_parameter("max_start_error_m").value)
        self.max_target_jump = float(self.get_parameter("max_target_jump_m").value)
        self.tolerance = float(self.get_parameter("position_tolerance_m").value)
        self.gain = float(self.get_parameter("gain_per_sec").value)
        self.max_speed = float(self.get_parameter("max_speed_mps").value)
        if not (0 < self.max_age <= 2 and 0 < self.tolerance < self.max_start_error <= 0.5
                and 0 < self.max_target_jump <= 0.25 and 0 < self.gain <= 5
                and 0 < self.max_speed <= 0.1 and 0.01 <= self.standoff_m <= 0.5):
            raise ValueError("Invalid flower controller parameters")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.twist_publisher = self.create_publisher(TwistStamped, "/strawberry/flower_twist", 10)
        self.clutch_publisher = self.create_publisher(Bool, "/strawberry/flower_clutch", 10)
        if self.input_mode == "selected":
            self.create_subscription(FlowerDetection, "/flower_vision/selected_target", self.on_selected, 10)
            self.create_subscription(Int32, "/flower_vision/selected_id", self.on_selection_state, 10)
        else:
            self.create_subscription(PointStamped, "/strawberry/flower_approach_point", self.on_target, 10)
        self.create_subscription(Bool, "/strawberry/flower_control_enabled", self.on_enabled, 10)
        self.create_subscription(Int8, "/strawberry/servo_status", self.on_servo_status, 10)
        self.enabled = False
        self.faulted = False
        self.target = None
        self.target_stamp = None
        self.target_received_at = 0.0
        self.target_id = None
        self.confirmed_id = None
        self.enabled_at_s = 0.0
        self.scene_ready = False
        self.scene_received_at = 0.0
        self.create_subscription(Bool, "/strawberry/flower_scene_ready", self.on_scene_ready, 10)
        self.started = False
        self.create_timer(0.05, self.tick)

    def on_enabled(self, message):
        if message.data and not self.enabled:
            self.faulted = False
            self.started = False
            self.target = None  # Require a new observation after enabling.
            self.target_id = None
            self.enabled_at_s = self.get_clock().now().nanoseconds / 1e9
        if not message.data and self.enabled:
            self.target = None
            self.started = False
        self.enabled = message.data

    def on_scene_ready(self, message):
        self.scene_ready = message.data
        self.scene_received_at = time.monotonic()
        if not message.data:
            self.started = False
            self.stop()

    def on_selection_state(self, message):
        self.confirmed_id = message.data
        if not self.enabled:
            return
        if self.target_id is not None and message.data >= 0 and message.data != self.target_id:
            self.faulted = True
        if message.data < 0 or self.faulted:
            self.target = None
            self.started = False
            self.stop()

    def on_selected(self, message):
        if not self.enabled or self.faulted:
            return
        if self.target_id is not None and message.id != self.target_id:
            self.faulted = True
            self.target = None
            self.stop()
            self.get_logger().error("Selected flower changed; disable and re-enable flower control")
            return
        if message.id != self.confirmed_id:
            self.target = None
            self.stop()
            return
        try:
            _, point, stamp = selected_target(
                message, self.fixed_frame, self.standoff_m,
                self.get_clock().now().nanoseconds / 1e9, self.max_age)
            if stamp.nanoseconds / 1e9 <= self.enabled_at_s:
                raise ValueError("Waiting for an observation made after enabling")
        except ValueError as error:
            self.target = None
            self.started = False
            self.stop()
            self.get_logger().warn(str(error), throttle_duration_sec=5.0)
            return
        self.target_id = message.id
        target = PointStamped()
        target.header.frame_id = self.fixed_frame
        target.header.stamp = stamp.to_msg()
        target.point.x, target.point.y, target.point.z = point
        self.on_target(target)

    def on_servo_status(self, message):
        if self.enabled and message.data in (2, 4, 5):
            self.faulted = True
            self.get_logger().error(
                f"Servo stopped with status {message.data}; disable and re-enable flower control to reset",
                throttle_duration_sec=5.0)

    def on_target(self, message):
        if message.header.frame_id != self.fixed_frame:
            return
        point = (message.point.x, message.point.y, message.point.z)
        if not all(math.isfinite(value) for value in point):
            return
        stamp = Time.from_msg(message.header.stamp)
        age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) / 1e9
        if stamp.nanoseconds == 0 or age < -0.1 or age > self.max_age:
            return
        if self.enabled and self.target is not None:
            jump = math.dist(point, self.target)
            if jump > self.max_target_jump:
                self.faulted = True
                self.get_logger().error(
                    f"Flower target jumped {jump:.3f} m; disable and re-enable to reset",
                    throttle_duration_sec=5.0)
                return
        self.target = point
        self.target_stamp = stamp
        self.target_received_at = time.monotonic()

    def stop(self):
        self.clutch_publisher.publish(Bool(data=False))

    def tick(self):
        if self.input_mode == "selected" and (not self.scene_ready or time.monotonic() - self.scene_received_at > 1.0):
            self.started = False
            self.stop()
            return
        if not self.enabled or self.faulted or self.target is None:
            self.stop()
            return
        age = (self.get_clock().now().nanoseconds - self.target_stamp.nanoseconds) / 1e9
        if (age < -0.1 or age > self.max_age
                or time.monotonic() - self.target_received_at > self.max_age):
            self.target = None
            self.started = False
            self.stop()
            return
        try:
            fixed_tf = self.tf_buffer.lookup_transform(self.fixed_frame, self.ee_frame, Time())
            tf_stamp = Time.from_msg(fixed_tf.header.stamp)
            tf_age = (self.get_clock().now().nanoseconds - tf_stamp.nanoseconds) / 1e9
            if not -0.1 <= tf_age <= self.max_age or tf_stamp.nanoseconds == 0:
                self.started = False
                self.stop()
                return
            fixed_from_ee = from_tf(fixed_tf)
            base_from_fixed = from_tf(self.tf_buffer.lookup_transform(
                self.base_frame, self.fixed_frame, tf_stamp))
        except (TransformException, ValueError) as error:
            self.started = False
            self.get_logger().warn(f"Flower controller TF unavailable: {error}",
                                   throttle_duration_sec=5.0)
            self.stop()
            return
        error_fixed = tuple(target - actual for target, actual in
                            zip(self.target, fixed_from_ee.translation))
        distance = math.sqrt(sum(value * value for value in error_fixed))
        if not self.started:
            if distance > self.max_start_error:
                self.faulted = True
                self.get_logger().error(
                    f"Approach target is {distance:.3f} m away; move closer manually before enabling")
                self.stop()
                return
            self.started = True
        if distance <= self.tolerance:
            self.stop()
            return
        speed = min(self.max_speed, self.gain * distance)
        velocity_fixed = tuple(speed * component / distance for component in error_fixed)
        velocity_base = rotate(base_from_fixed.rotation, velocity_fixed)
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = self.base_frame
        (command.twist.linear.x, command.twist.linear.y,
         command.twist.linear.z) = velocity_base
        self.twist_publisher.publish(command)
        self.clutch_publisher.publish(Bool(data=True))


def main():
    rclpy.init()
    node = FlowerApproachController()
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
