"""Run with ROS_DOMAIN_ID=91: vision/selection keep working without transient TF."""

import importlib.util
import os
from pathlib import Path
import sys
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32
from strawberry_vision_msgs.msg import FlowerDetection, FlowerDetectionArray
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster

from strawberry_flower_vision.nodes.flower_perception_node import FlowerPerceptionNode
from strawberry_flower_vision.nodes.target_selector_node import TargetSelectorNode

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM / "scripts"))
from flower_transform import FlowerTransform

pytestmark = pytest.mark.skipif(os.environ.get("ROS_DOMAIN_ID") != "91",
                                reason="ROS graph tests require isolated domain 91")


def test_detection_selection_and_ee_diagnostics_without_flower_tf():
    spec = importlib.util.spec_from_file_location("vision_synthetic_fixture",
        SIM.parent / "strawberry_flower_vision/test/test_core.py")
    fixture = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fixture)
    bgr, depth = fixture.synthetic_flower(np.array([.05, -.03, .85]), [0, 0, -1])
    intr = fixture.INTR
    rclpy.init(args=["--ros-args", "-p", "target_frame:=gazebo_world", "-p", "height_frame:=gazebo_world",
                     "-p", "check_reachability:=false", "-p", "input_mode:=selected", "-p", "fixed_frame:=gazebo_world"])
    executor = SingleThreadedExecutor()
    nodes = []
    try:
        perception, selector, diagnostics = FlowerPerceptionNode(), TargetSelectorNode(), FlowerTransform()
        monitor = rclpy.create_node("transient_flower_tf_regression")
        nodes = [perception, selector, diagnostics, monitor]
        for node in nodes:
            executor.add_node(node)
        assert not perception.publish_tf and perception.tf_broadcaster is None
        assert not selector.publish_tf and selector.tf_broadcaster is None
        state, dynamic_frames = {}, []
        monitor.create_subscription(FlowerDetectionArray, "/flower_vision/flowers", lambda m: state.update(flowers=m), 10)
        monitor.create_subscription(FlowerDetection, "/flower_vision/selected_target", lambda m: state.update(selected=m), 10)
        monitor.create_subscription(Int32, "/flower_vision/selected_id", lambda m: state.update(selected_id=m.data), 10)
        monitor.create_subscription(PoseStamped, "/strawberry/flower_pose_ee", lambda m: state.update(ee=m), 10)
        monitor.create_subscription(TFMessage, "/tf", lambda m: dynamic_frames.extend(t.child_frame_id for t in m.transforms), 10)
        static = StaticTransformBroadcaster(monitor)
        transforms = []
        for parent, child in [("gazebo_world", "camera_optical"), ("gazebo_world", "base_footprint"),
                              ("base_footprint", "base_link"), ("base_link", "arm_tool_link")]:
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = parent, child
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        static.sendTransform(transforms)
        rgb_pub = monitor.create_publisher(Image, "/head_front_camera/rgb/image_raw", 10)
        depth_pub = monitor.create_publisher(Image, "/head_front_camera/depth/image_raw", 10)
        info_pub = monitor.create_publisher(CameraInfo, "/head_front_camera/depth/camera_info", 10)

        def publish_frame(color):
            stamp = monitor.get_clock().now().to_msg()
            rgb = Image(height=intr.height, width=intr.width, encoding="bgr8", step=intr.width * 3, data=color.tobytes())
            rgb.header.frame_id, rgb.header.stamp = "camera_optical", stamp
            image = Image(height=intr.height, width=intr.width, encoding="32FC1", step=intr.width * 4, data=depth.tobytes())
            image.header = rgb.header
            info = CameraInfo(height=intr.height, width=intr.width,
                              k=[intr.fx, 0., intr.cx, 0., intr.fy, intr.cy, 0., 0., 1.])
            info.header = rgb.header
            rgb_pub.publish(rgb)
            depth_pub.publish(image)
            info_pub.publish(info)

        def frames_until(predicate, color, timeout):
            end, next_frame = time.monotonic() + timeout, 0.0
            while time.monotonic() < end:
                if time.monotonic() >= next_frame:
                    publish_frame(color)
                    next_frame = time.monotonic() + .1
                executor.spin_once(timeout_sec=.01)
                if predicate():
                    return True
            return False

        assert frames_until(lambda: "selected" in state and "ee" in state, bgr, 8)
        assert state["selected"].header.frame_id == "gazebo_world"
        assert state["ee"].header.frame_id == "arm_tool_link"
        assert abs(state["selected"].standoff_distance - .15) < 1e-5
        assert state["flowers"].flowers
        assert not dynamic_frames
        blank = np.full_like(bgr, (40, 110, 50))
        assert frames_until(lambda: state.get("selected_id") == -1 and not state["flowers"].flowers, blank, 5)
        assert not dynamic_frames, "Removed tracks/cleared selections must leave no flower frames in robot TF"
    finally:
        executor.shutdown()
        for node in nodes:
            listener = getattr(node, "tf_listener", None)
            if listener is not None and hasattr(listener, "executor"):
                listener.executor.shutdown()
                listener.dedicated_listener_thread.join(timeout=2)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
