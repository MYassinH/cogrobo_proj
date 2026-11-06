#!/usr/bin/env python3
"""Temporary TF-backed perception stand-in for a single simulated flower.

The CSV centre and normal are approximate. This publisher is opt-in and must
be removed from the launch once a real perception node provides the pose.
"""

import csv
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from flower_geometry import Transform, compose
from flower_transform import from_tf, pose_message


class DemoFlowerPose(Node):
    def __init__(self):
        super().__init__("strawberry_demo_flower_pose")
        self.declare_parameter("flower_name", "flower_left_01_1")
        self.declare_parameter("camera_frame", "head_front_camera_color_optical_frame")
        flower_name = self.get_parameter("flower_name").value
        self.camera_frame = self.get_parameter("camera_frame").value
        path = (Path(get_package_share_directory("strawberry_greenhouse_sim"))
                / "worlds/flower_ground_truth.csv")
        with path.open(newline="", encoding="utf-8") as stream:
            row = next((entry for entry in csv.DictReader(stream)
                        if entry["name"] == flower_name), None)
        if row is None:
            raise ValueError(f"Flower {flower_name} not found in {path}")
        # The left bed faces the aisle toward world -Y. This normal is only a
        # plausible demo orientation, not a measured surface normal.
        s = math.sqrt(0.5)
        self.world_from_flower = Transform(
            (float(row["x"]), float(row["y"]), float(row["z"])),
            (s, 0.0, 0.0, s))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(PoseStamped, "/strawberry/flower_pose_camera", 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().warn(
            f"Publishing approximate demo pose for {flower_name}; normal is assumed, not perceived")

    def tick(self):
        try:
            stamped_tf = self.tf_buffer.lookup_transform(self.camera_frame, "world", Time())
            if stamped_tf.header.stamp.sec == 0 and stamped_tf.header.stamp.nanosec == 0:
                return
            camera_from_flower = compose(from_tf(stamped_tf), self.world_from_flower)
        except (TransformException, ValueError):
            return
        self.publisher.publish(pose_message(
            camera_from_flower, self.camera_frame, stamped_tf.header.stamp))


def main():
    rclpy.init()
    node = DemoFlowerPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
