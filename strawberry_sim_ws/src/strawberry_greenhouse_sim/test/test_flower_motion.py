"""Frozen target geometry, staged execution, and exclusive arm ownership regressions."""

import json
import math
from pathlib import Path
import sys
import time
from unittest.mock import Mock, patch

import pytest
from rclpy.time import Time
from std_msgs.msg import Bool, Int32, String
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from strawberry_vision_msgs.msg import FlowerDetection

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from flower_geometry import Transform, compose, rotate
from flower_motion import (PAL_GRIPPER_FRONT_OFFSET, LockedFlower, alignment_waypoints, orientation_error,
                           pointing_orientation, scale_trajectory_from_tip, wrist_at_tip)
from flower_motion_controller import FlowerMotionController
from ee_command_gate import CommandGate


def observation():
    message = FlowerDetection(id=7, stage="open", hits=10, confidence=.9, pose_quality=.9,
                              last_seen=100., standoff_distance=.15, reachable=-1)
    message.header.frame_id = "gazebo_world"
    message.header.stamp = Time(seconds=100).to_msg()
    message.contact_pose.orientation.w = 1.
    message.standoff_pose.orientation.w = 1.
    message.standoff_pose.position.z = .15
    message.approach_direction.z = -1.
    return message


def motion():
    node = object.__new__(FlowerMotionController)
    node.lock = None
    node.locked_at = 0.
    node.fixed_frame, node.standoff, node.manual_id = "gazebo_world", .15, None
    node.owns_arm = node.running = node.mode_enabled = False
    node.saw_disabled = True
    node.goal_pending = node.goal_handle = node.goal_result = node.job = None
    node.ready_trajectory = None
    node.alignment_attempt, node.alignment_rolls = 0, (0.,)
    node.cancel_requested = node.servo_paused = False
    node.publish_state = Mock()
    node.stop_execution = Mock()
    node.tip_frame, node.tip_reference_frame = "flower_contact_tip", "gripper_grasping_frame"
    node.reference_from_tip = Transform(PAL_GRIPPER_FRONT_OFFSET, (0.,0.,0.,1.))
    return node


@pytest.fixture(autouse=True)
def fake_clock():
    clock = Mock()
    clock.now.return_value = Time(seconds=100.1)
    with patch.object(FlowerMotionController, "get_clock", return_value=clock):
        yield


@pytest.mark.parametrize("direction", [(1,0,0),(-1,0,0),(0,0,1),(0,0,-1),(.2,-.3,.8)])
def test_pointing_axis_aligns_even_for_antiparallel_normals(direction):
    q = pointing_orientation((0.,0.,0.,1.), direction)
    expected = tuple(v/math.hypot(*direction) for v in direction)
    assert rotate(q, (1.,0.,0.)) == pytest.approx(expected, abs=1e-8)


def test_alignment_holds_fingertip_while_wrist_rotates():
    offset = Transform((.23995,0.,0.), (math.sqrt(.5),0.,0.,math.sqrt(.5)))
    point = (.1,1.3,.84)
    end_q = pointing_orientation((0.,0.,0.,1.), (0.,0.,-1.))
    waypoints = alignment_waypoints(point, (0.,0.,0.,1.), end_q, offset)
    assert len(waypoints) > 20
    for wrist in waypoints:
        assert compose(wrist, offset).translation == pytest.approx(point, abs=1e-9)
    assert orientation_error(waypoints[-1].rotation, end_q) < 1e-7


def test_final_waypoint_places_fingertip_on_flower_not_internal_grasp_origin():
    offset = Transform((.23995,0.,0.), (0.,0.,0.,1.))
    flower = (.1,1.3,.69)
    q = pointing_orientation((0.,0.,0.,1.), (0.,0.,-1.))
    wrist = wrist_at_tip(flower, q, offset)
    assert wrist.translation[2] == pytest.approx(.92995)
    assert compose(wrist, offset).translation == pytest.approx(flower)
    grasp = compose(wrist, Transform((.1412,0.,0.), (0.,0.,0.,1.)))
    assert math.dist(grasp.translation, flower) == pytest.approx(.09875)


def test_contact_tip_matches_installed_finger_mesh_front():
    """Independent visual bounds catch using the internal grasp origin as the tip."""
    import struct
    import xml.etree.ElementTree as ET
    mesh = Path('/opt/ros/humble/share/pal_gripper_description/meshes/gripper_finger_link.stl')
    if not mesh.exists():
        pytest.skip('Installed PAL gripper mesh unavailable')
    robot = ET.parse(Path(__file__).resolve().parents[3] / 'vr_preview/robot_description.urdf').getroot()
    data = mesh.read_bytes()
    vertices = [struct.unpack_from('<fff', data, 84+50*i+12+12*j)
                for i in range(struct.unpack_from('<I', data, 80)[0]) for j in range(3)]
    grasp_origin = robot.find("joint[@name='gripper_grasping_frame_joint']/origin")
    grasp_xyz = tuple(map(float, grasp_origin.get('xyz').split()))
    roll,pitch,yaw = (float(v)/2 for v in grasp_origin.get('rpy').split())
    cr,sr,cp,sp,cy,sy = math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch),math.cos(yaw),math.sin(yaw)
    grasp_q = (sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy,cr*cp*cy+sr*sp*sy)
    tip = compose(Transform(grasp_xyz, grasp_q), Transform(PAL_GRIPPER_FRONT_OFFSET,(0.,0.,0.,1.)))
    for side in ('left','right'):
        joint_z = float(robot.find(f"joint[@name='gripper_{side}_finger_joint']/origin").get('xyz').split()[2])
        assert tip.translation[2] == pytest.approx(joint_z + min(v[2] for v in vertices), abs=1e-6)
    assert tip.translation[:2] == pytest.approx((0.,0.),abs=1e-6)


def test_retiming_evaluates_offset_contact_tip_not_just_grasp_link():
    node = motion()
    node.stage, node.speed, node.final_speed = 'aligning', .03, .005
    node.prepare_execution = Mock()
    from geometry_msgs.msg import PoseStamped
    futures = []
    for q in [(0.,0.,0.,1.), (0.,0.,math.sqrt(.5),math.sqrt(.5))]:
        pose = PoseStamped()
        pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=q
        response = Mock(pose_stamped=[pose]); response.error_code.val = 1
        future = Mock(); future.result.return_value = response; futures.append(future)
    node.retime_jobs, node.retime_trajectory = futures, Mock()
    with patch('flower_motion_controller.scale_trajectory_from_tip') as scale:
        node.retiming_ready()
    poses = scale.call_args.args[1]
    assert poses[0].translation == pytest.approx((.09875,0.,0.))
    assert poses[1].translation == pytest.approx((0.,.09875,0.))


def test_live_pose_applies_finger_front_offset_in_the_rotating_grasp_frame():
    from geometry_msgs.msg import TransformStamped
    node = motion()
    node.fixed_frame,node.wrist_frame,node.base_frame = 'gazebo_world','arm_tool_link','base_footprint'
    wrist,grasp,base = TransformStamped(),TransformStamped(),TransformStamped()
    for tf in (wrist,grasp,base):
        tf.header.stamp = Time(seconds=100).to_msg()
        tf.transform.rotation.w = 1.
    wrist.transform.translation.x,wrist.transform.translation.y,wrist.transform.translation.z = 1.,2.,3.
    wrist.transform.rotation.y = wrist.transform.rotation.w = math.sqrt(.5)
    grasp.transform.translation.x = .1412
    grasp.transform.rotation.x = grasp.transform.rotation.w = math.sqrt(.5)
    node.buffer = Mock()
    node.buffer.lookup_transform.side_effect = [wrist,grasp,base]
    node.update_pose()
    assert node.tip.translation == pytest.approx((1.,2.,3.-.23995))
    assert node.buffer.lookup_transform.call_args_list[1].args[1] == 'gripper_grasping_frame'


def test_occlusion_and_new_measurements_do_not_move_locked_pose():
    node = motion()
    node.on_selected(observation())
    locked = node.lock
    changed = observation()
    changed.contact_pose.position.x = .08
    changed.blocking_points = 200
    changed.last_seen = 1.
    node.on_selected(changed)
    node.on_flowers(Mock(flowers=[]))
    assert node.lock is locked
    assert node.lock.contact.translation == (0.,0.,0.)
    assert node.lock.normal == (0.,0.,1.)
    assert node.lock.last_seen == 100.  # Never pretend the estimate was just observed.


def test_depth_obstruction_does_not_override_geometric_lock_but_quality_still_matters():
    node = motion()
    message = observation()
    message.blocking_points, message.reachable = 200, 0
    node.acquire(message)
    assert node.lock.id == 7  # Full collision-aware path planning decides motion validity.
    node.lock = None
    message.pose_quality = .01
    node.acquire(message)
    assert node.lock is None


def test_explicit_target_change_cancels_before_replacing_lock():
    node = motion()
    node.on_selected(observation())
    node.running = node.owns_arm = True
    node.abort = Mock()
    node.on_request(Int32(data=8))
    node.abort.assert_called_once()
    assert node.lock is None and node.manual_id == 8


def test_restart_with_existing_enabled_mode_does_not_restart_motion():
    node = motion()
    node.saw_disabled = False
    node.on_mode(Bool(data=True))
    assert not node.running and node.phase == "blocked"
    assert "Disable and re-enable" in node.reason


def test_partial_alignment_or_final_path_is_never_executed():
    node = motion()
    response = Mock(fraction=.8)
    response.error_code.val = 1
    node.stage = "aligning"
    with pytest.raises(ValueError, match="Cannot complete"):
        node.cartesian_ready(response)
    node.stage = "approaching"
    with pytest.raises(ValueError, match="Cannot complete"):
        node.cartesian_ready(response)
    assert node.goal_pending is None


def test_partial_connector_falls_back_to_collision_aware_joint_plan():
    node = motion()
    node.stage = "positioning"
    node.plan_connector = Mock()
    response = Mock(fraction=.3)
    response.error_code.val = 1
    node.cartesian_ready(response)
    node.plan_connector.assert_called_once()


def test_connector_goal_constrains_fingertip_even_with_wrist_orientation_tolerance():
    node = motion()
    node.planner = Mock(); node.queue = Mock()
    node.base_frame,node.wrist_frame,node.group = 'base_footprint','arm_tool_link','arm'
    node.world_from_base = Transform((0.,0.,0.),(0.,0.,0.,1.))
    node.wrist_from_tip = Transform((.23995,0.,0.),(0.,0.,0.,1.))
    node.stage_goal = Transform((.1,.2,.3),(0.,0.,0.,1.))
    node.plan_connector()
    request = node.planner.call_async.call_args.args[0].motion_plan_request
    goal = request.goal_constraints[0].position_constraints[0]
    assert goal.target_point_offset.x == pytest.approx(.23995)
    region = goal.constraint_region
    assert region.primitive_poses[0].position.x == pytest.approx(.33995)
    assert region.primitives[0].dimensions[0] < .003


def test_failed_alignment_tries_free_roll_without_changing_normal_or_moving():
    node = motion()
    node.lock = LockedFlower.make(7, Transform((0.,0.,0.),(0.,0.,0.,1.)), .15, 100.)
    node.stage = "aligning"
    node.base_aligned_q = pointing_orientation((0.,0.,0.,1.),(0.,0.,-1.))
    node.alignment_rolls = (0., math.pi/2)
    node.plan_stage = Mock()
    response = Mock(fraction=.9)
    response.error_code.val = 1
    node.cartesian_ready(response)
    node.plan_stage.assert_called_once()
    assert rotate(node.aligned_q,(1.,0.,0.)) == pytest.approx((0.,0.,-1.))
    assert node.goal_pending is None


def test_cancel_keeps_arm_owned_until_action_result_and_servo_restore():
    node = motion()
    node.running = node.owns_arm = node.servo_paused = True
    node.lock = LockedFlower.make(7, Transform((0,0,0),(0,0,0,1)), .15, 100.)
    node.goal_handle = Mock()
    node.goal_result = Mock()
    node.goal_result.done.return_value = False
    node.release_arm = Mock()
    node.abort("operator stop", blocked=False)
    assert node.owns_arm and node.cancel_requested
    node.goal_handle.cancel_goal_async.assert_called_once()
    node.release_arm.assert_not_called()
    node.goal_result.done.return_value = True
    node.poll_execution()
    node.release_arm.assert_called_once()


def test_cancellation_during_servo_pause_waits_for_pause_response():
    node = motion()
    node.running = node.owns_arm = True
    node.job = (Mock(), node.paused, time.monotonic()+8)
    node.release_arm = Mock()
    node.abort("stop", blocked=False)
    assert node.job is not None
    node.release_arm.assert_not_called()
    node.paused(Mock(success=True))
    assert node.servo_paused
    node.release_arm.assert_called_once()


def test_trajectory_scaling_never_speeds_up_and_preserves_derivatives():
    trajectory = RobotTrajectory()
    trajectory.joint_trajectory.joint_names = ["arm_1_joint"]
    for i in range(3):
        point = JointTrajectoryPoint(positions=[i*.01], velocities=[.1], accelerations=[.2])
        point.time_from_start.nanosec = i*100_000_000
        trajectory.joint_trajectory.points.append(point)
    poses = [Transform((i*.002,0.,0.),(0.,0.,0.,1.)) for i in range(3)]
    scale_trajectory_from_tip(trajectory, poses, .005)
    point = trajectory.joint_trajectory.points[-1]
    seconds = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
    assert seconds == pytest.approx(1.0)
    assert point.velocities[0] == pytest.approx(.02)
    assert point.accelerations[0] == pytest.approx(.008)
    trajectory.joint_trajectory.points[-1].time_from_start.nanosec = 0
    trajectory.joint_trajectory.points[-1].time_from_start.sec = 0
    with pytest.raises(ValueError, match="time"):
        scale_trajectory_from_tip(trajectory, poses, .005)


def test_gate_acknowledges_exclusive_ownership_and_cancels_only_owned_goal():
    gate = object.__new__(CommandGate)
    gate.trajectory_active = False
    gate.motion_session = gate.motion_goal_id = ""
    gate.interlock_ack = Mock()
    gate.cancel_motion = Mock()
    gate.stop_execution = Mock()
    gate.cancel_motion.service_is_ready.return_value = True
    gate.last_cancel_at = 0.
    session, goal = "ab"*16, "cd"*16
    state = {"trajectoryActive":True, "session":session, "goalId":goal}
    gate.on_motion_state(String(data=json.dumps(state)))
    assert gate.trajectory_active and not gate.clutch
    assert gate.interlock_ack.publish.call_args.args[0].data == session+":"+goal
    gate.motion_at = time.monotonic()-2
    with patch.object(CommandGate,"get_logger",return_value=Mock()):
        gate.watch_motion(time.monotonic())
    request = gate.cancel_motion.call_async.call_args.args[0]
    assert list(request.goal_info.goal_id.uuid) == list(bytes.fromhex(goal))
    assert gate.trajectory_active  # Heartbeat loss never falls back to manual input.
    gate.on_motion_state(String(data=json.dumps({"trajectoryActive":False,"session":"ef"*16,"goalId":""})))
    assert gate.trajectory_active
    gate.on_motion_state(String(data=json.dumps({"trajectoryActive":False,"session":session,"goalId":""})))
    assert not gate.trajectory_active


def test_fk_timing_requests_are_bounded_to_service_queue_capacity():
    node = motion()
    node.fk = Mock()
    node.fk.service_is_ready.return_value = True
    def future(_request):
        result = Mock()
        result.done.return_value = False
        return result
    node.fk.call_async.side_effect = future
    node.base_frame, node.tip_frame = "base_footprint", "gripper_grasping_frame"
    trajectory = RobotTrajectory()
    trajectory.joint_trajectory.joint_names = ["arm_1_joint"]
    trajectory.joint_trajectory.points = [JointTrajectoryPoint(positions=[i*.01]) for i in range(20)]
    node.retime(trajectory)
    assert node.fk.call_async.call_count == 4
    assert all(call.args[0].fk_link_names == ['gripper_grasping_frame'] for call in node.fk.call_async.call_args_list)
    node.dispatch_fk()
    assert node.fk.call_async.call_count == 4
    for item in node.retime_jobs[:4]:
        item.done.return_value = True
    node.dispatch_fk()
    assert node.fk.call_async.call_count == 8
