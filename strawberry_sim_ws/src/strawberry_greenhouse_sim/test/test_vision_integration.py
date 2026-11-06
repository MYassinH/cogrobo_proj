"""Regression tests for vision target validation, controller stops and launch wiring."""

import importlib.util
import math
from pathlib import Path
import sys
import time
from unittest.mock import Mock, patch

import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped
from launch import LaunchContext
from rclpy.clock import Clock
from rclpy.time import Time
from std_msgs.msg import Bool, Int32
from strawberry_vision_msgs.msg import FlowerDetection, FlowerDetectionArray

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM / "scripts"))
from flower_target import selected_target
from flower_approach_controller import FlowerApproachController
from flower_transform import FlowerTransform
from strawberry_flower_vision.nodes.target_selector_node import TargetSelectorNode
from strawberry_flower_vision.selection import SelectionWeights


def target(seen=None, flower_id=1):
    seen = Clock().now().nanoseconds / 1e9 if seen is None else seen
    msg = FlowerDetection()
    msg.header.frame_id = "gazebo_world"
    msg.header.stamp = Time(nanoseconds=round(seen * 1e9)).to_msg()
    msg.last_seen = seen
    msg.id, msg.stage, msg.hits = flower_id, "open", 5
    msg.pose_quality, msg.confidence = 0.9, 0.9
    msg.contact_pose.orientation.w = 1.0
    msg.standoff_pose.orientation.w = 1.0
    msg.standoff_distance = 0.15
    msg.standoff_pose.position.z = 0.15
    msg.approach_direction.z = -1.0
    msg.reachable = -1
    return msg


def controller():
    node = object.__new__(FlowerApproachController)
    node.enabled, node.faulted, node.started = True, False, False
    node.target = node.target_stamp = node.target_id = None
    node.confirmed_id = 1
    node.target_received_at, node.enabled_at_s = 0.0, 0.0
    node.input_mode, node.scene_ready, node.scene_received_at = "selected", True, time.monotonic()
    node.fixed_frame, node.base_frame, node.ee_frame = "gazebo_world", "base_link", "arm_tool_link"
    node.standoff_m, node.max_age = 0.15, 0.5
    node.max_start_error, node.max_target_jump = 0.25, 0.05
    node.tolerance, node.gain, node.max_speed = 0.01, 0.8, 0.03
    node.clutch_publisher, node.twist_publisher = Mock(), Mock()
    node.tf_buffer = Mock()
    transform = TransformStamped()
    transform.header.stamp = Clock().now().to_msg()
    transform.transform.rotation.w = 1.0
    node.tf_buffer.lookup_transform.return_value = transform
    return node


@pytest.fixture(autouse=True)
def mock_node_services():
    with patch.object(FlowerApproachController, "get_clock", return_value=Clock()), \
         patch.object(FlowerApproachController, "get_logger", return_value=Mock()):
        yield


def test_uses_actual_last_seen_instead_of_republished_header():
    msg = target(100.0)
    msg.header.stamp = Time(seconds=110).to_msg()
    with pytest.raises(ValueError, match="recently"):
        selected_target(msg, "gazebo_world", 0.15, 110.0, 0.5)


@pytest.mark.parametrize("change", [
    lambda m: setattr(m, "last_seen", float("nan")),
    lambda m: setattr(m, "last_seen", m.last_seen + 2),
    lambda m: setattr(m, "id", -1),
    lambda m: setattr(m.header, "frame_id", "world"),
    lambda m: setattr(m, "stage", "bud"),
    lambda m: setattr(m, "hits", 1),
    lambda m: setattr(m, "confidence", 0.1),
    lambda m: setattr(m, "pose_quality", 0.0),
    lambda m: setattr(m, "blocking_points", 41),
    lambda m: setattr(m, "reachable", 0),
    lambda m: setattr(m, "standoff_distance", 0.10),
    lambda m: setattr(m.standoff_pose.position, "z", 0.10),
    lambda m: setattr(m.approach_direction, "z", 1.0),
    lambda m: setattr(m.contact_pose.orientation, "w", 0.0),
    lambda m: setattr(m.contact_pose.position, "x", float("inf")),
])
def test_invalid_target_cannot_guide_motion(change):
    msg = target(100.0)
    change(msg)
    with pytest.raises(ValueError):
        selected_target(msg, "gazebo_world", 0.15, 100.1, 0.5)


def test_normal_controls_standoff_and_preserves_observation_time():
    msg = target(100.0)
    msg.contact_pose.orientation.y = math.sqrt(0.5)
    msg.contact_pose.orientation.w = math.sqrt(0.5)
    msg.standoff_pose.position.x, msg.standoff_pose.position.z = 0.15, 0.0
    msg.approach_direction.x, msg.approach_direction.z = -1.0, 0.0
    _, point, stamp = selected_target(msg, "gazebo_world", 0.15, 100.1, 0.5)
    assert point == (0.15, 0.0, 0.0)
    assert stamp.nanoseconds == 100_000_000_000


def test_selection_does_not_enable_controller():
    node = controller()
    node.enabled = False
    node.on_selected(target())
    assert node.target is None
    node.tick()
    node.twist_publisher.publish.assert_not_called()
    assert not node.clutch_publisher.publish.call_args.args[0].data


def test_requires_an_observation_after_enable():
    node = controller()
    node.enabled_at_s = Clock().now().nanoseconds / 1e9
    node.on_selected(target(node.enabled_at_s - 0.1))
    assert node.target is None


def test_current_target_moves_slowly_but_even_nearby_id_change_latches_stop():
    node = controller()
    node.on_selected(target())
    node.tick()
    assert node.clutch_publisher.publish.call_args.args[0].data
    assert node.twist_publisher.publish.call_args.args[0].twist.linear.z == 0.03
    msg = target(flower_id=2)
    msg.contact_pose.position.x = msg.standoff_pose.position.x = 0.001
    node.on_selected(msg)
    assert node.faulted and node.target is None
    assert not node.clutch_publisher.publish.call_args.args[0].data
    node.on_selected(target())
    assert node.target is None
    node.on_enabled(Bool(data=False))
    node.on_enabled(Bool(data=True))
    assert not node.faulted and node.target_id is None


def test_quality_loss_and_missing_selection_stop_immediately():
    node = controller()
    node.on_selected(target())
    msg = target()
    msg.blocking_points = 41
    node.on_selected(msg)
    assert node.target is None and not node.clutch_publisher.publish.call_args.args[0].data
    node.on_selected(target())
    node.on_selection_state(Int32(data=-1))
    assert node.target is None and not node.clutch_publisher.publish.call_args.args[0].data
    node.on_selected(target())  # A delayed message from the previous selection must not restart.
    assert node.target is None


def test_stale_localization_and_missing_observations_stop():
    node = controller()
    node.on_selected(target())
    node.tf_buffer.lookup_transform.return_value.header.stamp = Time(seconds=1).to_msg()
    node.tick()
    assert not node.clutch_publisher.publish.call_args.args[0].data
    node.twist_publisher.publish.assert_not_called()
    node.target_received_at = time.monotonic() - 1.0
    node.tick()
    assert node.target is None


def test_missing_collision_scene_updates_stop_approach():
    node = controller()
    node.on_selected(target())
    node.started = True
    node.scene_received_at -= 2.0
    node.tick()
    assert not node.clutch_publisher.publish.call_args.args[0].data
    node.twist_publisher.publish.assert_not_called()
    assert not node.started
    node.on_scene_ready(Bool(data=False))
    assert not node.scene_ready


def test_collision_beds_follow_world_correction():
    from flower_geometry import Transform
    from register_beds import bed_object, localized_bed_object
    half = math.sqrt(.5)
    old = bed_object("left", 1.55, .1, .5, math.pi / 2)
    correction = Transform((-.5, .1, 0.), (0., 0., -half, half))
    localized = localized_bed_object("left", 1.55, correction)
    assert localized.header.frame_id == "odom"
    assert localized.pose.orientation.w == 1.0
    assert localized.id == old.id
    for axis in ("x", "y", "z"):
        assert getattr(localized.primitive_poses[0].position, axis) == pytest.approx(getattr(old.primitive_poses[0].position, axis))
    shifted = localized_bed_object("left", 1.55, Transform((-.3, .1, 0.), correction.rotation))
    assert shifted.primitive_poses[0].position.x - localized.primitive_poses[0].position.x == pytest.approx(.2)


def test_selected_diagnostics_use_world_and_original_observation_time():
    node = object.__new__(FlowerTransform)
    from collections import deque
    node.pending = deque()
    node.fixed_frame, node.standoff_m, node.max_age = "gazebo_world", 0.15, 0.5
    with patch.object(FlowerTransform, "get_clock", return_value=Clock()):
        msg = target()
        node.on_selected(msg)
    pose, point = node.pending[0]
    assert pose.header.frame_id == "gazebo_world"
    assert abs(Time.from_msg(pose.header.stamp).nanoseconds / 1e9 - msg.last_seen) < 1e-6
    assert point == (0.0, 0.0, 0.15)


def test_selector_excludes_known_unreachable_or_obstructed_targets():
    node = object.__new__(TargetSelectorNode)
    node.manual_id = node.selected_id = None
    node.mode, node.eligible, node.max_blocking, node.switch_margin = "auto", {"open"}, 40, 0.1
    bad, good = target(flower_id=1), target(flower_id=2)
    bad.score, good.score, bad.reachable = 0.9, 0.5, 0
    assert node.choose([bad, good]).id == 2
    bad.reachable, bad.blocking_points = -1, 100
    assert node.choose([bad, good]).id == 2


def test_ik_result_from_previous_robot_pose_is_discarded():
    node = object.__new__(TargetSelectorNode)
    old_context = (np.eye(4), np.eye(3))
    node.reach_context = (np.eye(4), np.eye(3))
    node.pending, node.reach_cache = {1}, {}
    future = Mock()
    future.result.return_value.error_code.val = 1
    node.on_ik(future, 1, np.zeros(3), old_context)
    assert not node.reach_cache and not node.pending


def test_transient_flower_tf_is_disabled_in_default_config():
    import yaml
    config = yaml.safe_load((SIM.parent / "strawberry_flower_vision/config/flower_vision.yaml").read_text())
    assert config["flower_vision"]["ros__parameters"]["publish_tf"] is False
    assert config["flower_target_selector"]["ros__parameters"]["publish_tf"] is False


@pytest.mark.parametrize("publish_tf", [False, True])
def test_selection_messages_survive_without_optional_debug_tf(publish_tf):
    node = object.__new__(TargetSelectorNode)
    node.robot_frame, node.ik_link = "base_footprint", "arm_tool_link"
    node.tf_buffer, node.tf_broadcaster = Mock(), Mock()
    node.reach_context, node.reach_cache = None, {}
    node.selected_id = node.manual_id = None
    node.min_hits, node.max_age = 3, 30.0
    node.mode, node.eligible, node.max_blocking, node.switch_margin = "auto", {"open"}, 40, .1
    node.weights = SelectionWeights()
    node.publish_tf = publish_tf
    for name in ("pub_ranked", "pub_selected", "pub_selected_id", "pub_mode", "pub_markers"):
        setattr(node, name, Mock())
    flower = target(100.0)
    message = FlowerDetectionArray(header=flower.header, flowers=[flower])
    with patch("strawberry_flower_vision.nodes.target_selector_node.lookup_matrix", return_value=(np.eye(4), False)):
        node.on_flowers(message)
        assert node.pub_selected.publish.call_args.args[0].id == 1
        assert node.pub_selected_id.publish.call_args.args[0].data == 1
        assert node.pub_markers.publish.call_args.args[0].markers
        if publish_tf:
            assert len(node.tf_broadcaster.sendTransform.call_args.args[0]) == 2
        else:
            node.tf_broadcaster.sendTransform.assert_not_called()
        message.flowers = []
        node.on_flowers(message)
        assert node.pub_selected_id.publish.call_args.args[0].data == -1


def test_launch_enforces_single_source_and_shared_standoff(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    spec = importlib.util.spec_from_file_location("greenhouse_launch", SIM / "launch/strawberry_tiago.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.generate_launch_description().entities
    context = LaunchContext()
    context.launch_configurations.update(flower_vision="True", flower_demo="True",
                                         flower_standoff_m="0.15", moveit="True", vr_bridge="True",
                                         flower_check_reachability="True", flower_evaluate="False", flower_output_dir="",
                                         start_x="0.1", start_y="0.5", start_yaw="1.5707963268")
    with pytest.raises(RuntimeError, match="mutually exclusive"):
        module.flower_nodes(context)
    context.launch_configurations["flower_demo"] = "False"
    actions = module.flower_nodes(context)
    assert len(actions) == 6  # diagnostics, autonomous, assisted, vision, bridge, collision scene
    included = next(action for action in actions if isinstance(action, module.IncludeLaunchDescription))
    assert dict(included.launch_arguments)["standoff_distance"] == "0.15"
    context.launch_configurations["flower_standoff_m"] = "nan"
    with pytest.raises(RuntimeError, match="between"):
        module.flower_nodes(context)
