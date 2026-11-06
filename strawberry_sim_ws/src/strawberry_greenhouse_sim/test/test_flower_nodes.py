"""Exercise stamped transform outputs and controller stop conditions."""

import importlib.util
from collections import deque
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import Mock, patch

from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.clock import Clock
from rclpy.time import Time
from std_msgs.msg import Bool, Int8

scripts = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(scripts))


def load(name):
    spec = importlib.util.spec_from_file_location(name, scripts / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


transform_module = load("flower_transform")
controller_module = load("flower_approach_controller")


def tf(x=0.0, y=0.0, z=0.0):
    result = TransformStamped()
    result.header.stamp = Clock().now().to_msg()
    result.transform.translation.x = float(x)
    result.transform.translation.y = float(y)
    result.transform.translation.z = float(z)
    result.transform.rotation.w = 1.0
    return result


class FlowerNodeTest(unittest.TestCase):
    def test_stamped_camera_pose_becomes_tool_pose_and_approach_point(self):
        node = object.__new__(transform_module.FlowerTransform)
        node.camera_frame = "camera"
        node.base_frame = "base_link"
        node.ee_frame = "arm_tool_link"
        node.fixed_frame = "odom"
        node.input_mode = "camera"
        node.standoff_m = 0.12
        node.max_age = 1.0
        node.pending = deque(maxlen=20)
        node.tf_buffer = Mock()
        node.legacy_fixed_publisher = None
        node.legacy_point_publisher = None
        node.tf_buffer.lookup_transform.side_effect = [tf(1, 0, 0), tf(0.2, 0, 0), tf()]
        for name in ("base_publisher", "ee_publisher", "fixed_publisher",
                     "point_publisher", "distance_publisher", "axial_publisher",
                     "lateral_publisher"):
            setattr(node, name, Mock())
        flower = PoseStamped()
        flower.header.frame_id = "camera"
        flower.header.stamp = Clock().now().to_msg()
        flower.pose.position.x = 1.5
        flower.pose.orientation.w = 1.0
        with patch.object(transform_module.FlowerTransform, "get_clock", return_value=Clock()):
            node.on_flower(flower)
            node.process_queue()
        self.assertEqual(len(node.pending), 0)
        ee_pose = node.ee_publisher.publish.call_args.args[0]
        self.assertEqual(ee_pose.header.frame_id, "arm_tool_link")
        self.assertEqual(ee_pose.header.stamp, flower.header.stamp)
        self.assertAlmostEqual(ee_pose.pose.position.x, 0.3)
        approach = node.point_publisher.publish.call_args.args[0]
        self.assertEqual(approach.header.frame_id, "odom")
        self.assertEqual(approach.header.stamp, flower.header.stamp)
        self.assertAlmostEqual(approach.point.x, 0.5)
        self.assertAlmostEqual(approach.point.z, 0.12)
        self.assertAlmostEqual(node.distance_publisher.publish.call_args.args[0].data, 0.3)

    def test_controller_commands_slow_motion_then_stops_on_stale_pose(self):
        node = object.__new__(controller_module.FlowerApproachController)
        node.fixed_frame = "odom"
        node.input_mode = "camera"
        node.base_frame = "base_link"
        node.ee_frame = "arm_tool_link"
        node.max_age = 0.5
        node.max_start_error = 0.25
        node.tolerance = 0.01
        node.gain = 0.8
        node.max_speed = 0.03
        node.enabled = True
        node.faulted = False
        node.started = False
        node.target = (0.1, 0, 0)
        node.target_stamp = Time.from_msg(Clock().now().to_msg())
        node.target_received_at = time.monotonic()
        node.twist_publisher = Mock()
        node.clutch_publisher = Mock()
        node.tf_buffer = Mock()
        node.tf_buffer.lookup_transform.side_effect = [tf(), tf()]
        with patch.object(controller_module.FlowerApproachController, "get_clock",
                          return_value=Clock()):
            node.tick()
        command = node.twist_publisher.publish.call_args.args[0]
        self.assertEqual(command.header.frame_id, "base_link")
        self.assertAlmostEqual(command.twist.linear.x, 0.03)
        self.assertTrue(node.clutch_publisher.publish.call_args.args[0].data)
        node.target_received_at -= 1.0
        with patch.object(controller_module.FlowerApproachController, "get_clock",
                          return_value=Clock()):
            node.tick()
        self.assertFalse(node.clutch_publisher.publish.call_args.args[0].data)


if __name__ == "__main__":
    unittest.main()
