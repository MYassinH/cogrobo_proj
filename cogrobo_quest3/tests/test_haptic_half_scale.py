"""Requested 2:1 travel, twice-speed tracking, early display and joint lease."""
import json,math,sys,time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
S=Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'
sys.path[:0]=[str(ROOT/'haptic'),str(S)]
from policy import Clutch,flower_axes
from speed_follow import OperatorSpeed
from flower_assistance import assisted_velocity
from flower_assisted_controller import AssistedController
from flower_motion_controller import FlowerMotionController,haptic_joint_timing_scale
from flower_motion import LockedFlower
from flower_geometry import Transform
from vr_state_bridge import VrStateBridge
from assisted_protocol import decode_command
from std_msgs.msg import String


@pytest.mark.parametrize('axis',[0,1,2])
def test_two_device_mm_request_one_robot_mm_with_matching_inverse_force_geometry(axis):
    c=Clutch(.5,.30);axes=flower_axes((.6,0.,.8));tip=(.015,0.,.02)
    target=dict(id=7,lastSeen=12.,position=[0.,0.,0.],normal=[.6,0.,.8])
    s=dict(position_m=[0.,0.,0.],buttons=0,calibrated=True,engaged=False)
    c.step(s,True,target,tip,axes);s['engaged']=True;c.step(s,True,target,tip,axes)
    s['position_m'][axis]=.002;command=c.step(s,True,target,tip,axes)
    assert np.allclose(np.array(command['planeTarget'])-tip,.001*np.array(axes[axis]))
    assert np.allclose(c.device_point(command['planeTarget']),s['position_m'])
    g=c.geometry(target,tip,dict(line_tolerance=.025,contact_margin=.002,resistance_scale=.01,resistance_distance=.05,hemisphere_radius=.04))
    assert g['hemisphere_radius']==pytest.approx(.077)
    assert g['contact_margin']==.004 and command['speed']==.30


def test_velocity_scale_is_half_with_the_new_ceiling_and_no_distance_gain_error():
    f=OperatorSpeed(True)
    for i in range(31):v=f.velocity({'velocity_m_s':[.04,0.,0.]},np.eye(3),.5,100.+i*.02,.30)
    assert v==pytest.approx((.02,0.,0.),abs=1e-9)


def velocity(response=1.,**changes):
    p=(0.,0.,.06)
    args=dict(tip=p,wrist=p,wrist_q=(0.,0.,0.,1.),center=(0.,0.,0.),normal=(0.,0.,1.),
        cursor=(.001,0.,.06),advance=0.,speed=.30,hemisphere_radius=.10,
        feed_forward_velocity=(0.,0.,0.),response_scale=response)
    args.update(changes);return assisted_velocity(**args)[2]


def test_haptic_position_response_and_near_flower_speed_are_doubled():
    slow=velocity();fast=velocity(2.)
    assert fast['tipVelocity'][0]==pytest.approx(2*slow['tipVelocity'][0])
    assert fast['maximumSpeed']==.30 and fast['responseScale']==2.
    args=dict(tip=(0.,0.,.02),wrist=(0.,0.,.02),cursor=(0.,0.,.002))
    assert velocity(2.,**args)['tipVelocity'][2]==pytest.approx(2*velocity(**args)['tipVelocity'][2])
    stopped=velocity(2.,tip=(0.,0.,.002),cursor=(0.,0.,-.1))
    assert stopped['tipVelocity'][2]>=0.


def test_new_haptic_ceiling_reaches_point_three_while_ordinary_pc_stays_capped():
    f=velocity(2.,tip=(0.,0.,.10),cursor=(0.,0.,.10),hemisphere_radius=.20,
        feed_forward_velocity=(.30,0.,0.),measured_velocity=(.30,0.,0.))
    assert f['tipVelocity']==pytest.approx((.30,0.,0.))
    pc=velocity(2.,hemisphere_radius=None,cursor=(.2,0.,.06))
    assert pc['maximumSpeed']==.06 and pc['responseScale']==1.


@pytest.mark.parametrize('stage,base_speed',[('positioning',.03),('approaching',.005)])
@pytest.mark.parametrize('haptic',[False,True])
def test_only_haptic_automatic_preparation_gets_requested_timing_multiplier(stage,base_speed,haptic):
    from geometry_msgs.msg import PoseStamped
    from unittest.mock import patch
    pose=PoseStamped();pose.pose.position.z=.1;pose.pose.orientation.w=1.
    f=Mock();f.result.return_value=SimpleNamespace(error_code=SimpleNamespace(val=1),pose_stamped=[pose])
    q=(0.,0.,0.,1.);trajectory=object()
    n=SimpleNamespace(retime_jobs=[f],reference_from_tip=Transform((0.,0.,0.),q),
        haptic_preparing=haptic,haptic_hemisphere=True,haptic_margin=.002,haptic_candidates=[],
        lock=LockedFlower(7,Transform((0.,0.,0.),q),(0.,0.,1.),(0.,0.,.15),12.,.04),
        tip=Transform((0.,0.,.15),q),world_from_base=Transform((0.,0.,0.),q),
        stage=stage,final_speed=.005,speed=.03,retime_trajectory=trajectory,prepare_execution=Mock())
    with patch('flower_motion_controller.scale_trajectory_from_tip',return_value=trajectory) as retime:
        FlowerMotionController.retiming_ready(n)
    assert retime.call_args.args[2]==pytest.approx(base_speed*(50 if haptic else 1))
    assert retime.call_args.kwargs['angular_speed']==pytest.approx(2. if haptic else .2)
    n.prepare_execution.assert_called_once_with(trajectory)
    if haptic:assert n.haptic_route['automaticSpeedFactor']==50.


def test_faster_automatic_rotation_does_not_retain_the_original_global_retiming_bottleneck():
    import copy
    from flower_motion import scale_trajectory_from_tip
    points=[SimpleNamespace(positions=[0.]*7,velocities=[.1]*7,accelerations=[.1]*7,time_from_start=SimpleNamespace(sec=i,nanosec=0)) for i in (0,1)]
    t=SimpleNamespace(joint_trajectory=SimpleNamespace(points=points))
    poses=[Transform((0.,0.,0.),(0.,0.,0.,1.)),Transform((.01,0.,0.),(0.,0.,math.sin(1.),math.cos(1.)))]
    slow=scale_trajectory_from_tip(copy.deepcopy(t),poses,1.5,angular_speed=.2)
    fast=scale_trajectory_from_tip(copy.deepcopy(t),poses,1.5,angular_speed=2.)
    def duration(x):
        s=x.joint_trajectory.points[-1].time_from_start
        return s.sec+s.nanosec/1e9
    assert duration(slow)==pytest.approx(10*duration(fast))
    assert duration(fast)>=1.,'Retiming must never accelerate past the original joint trajectory'


@pytest.mark.parametrize('preparing,hemisphere,expected',[(True,True,1.),(True,False,.1),(False,True,.1),(False,False,.1)])
def test_only_the_fast_haptic_sequence_uses_full_rated_planning_speeds(preparing,hemisphere,expected):
    n=SimpleNamespace(haptic_preparing=preparing,haptic_hemisphere=hemisphere)
    assert haptic_joint_timing_scale(n)==expected


@pytest.mark.parametrize('dt',[.01,.02,.05,.10,.20])
def test_tenfold_tracking_request_is_timestep_bounded_and_keeps_the_geometric_barrier(dt):
    from flower_workspace import contains
    tip=np.array((0.,0.,.05))
    f=velocity(20.,tip=tip,wrist=tip,cursor=(.001,0.,.05),speed=3.,dt=dt)
    assert f['maximumSpeed']==3. and f['responseScale']==20.
    assert f['tipVelocity'][0]*max(.02,dt)<=.00075+1e-10
    for request in ((3.,0.,0.),(0.,0.,-3.),(0.,0.,3.)):
        f=velocity(20.,tip=tip,wrist=tip,cursor=tip,speed=3.,dt=dt,feed_forward_velocity=request)
        horizon=max(.20,.20+max(.05,dt))
        endpoint=tip+horizon*np.array(f['tipVelocity'])
        assert contains(endpoint,(0.,0.,0.),(0.,0.,1.),.10,.002,tolerance=1e-9)


def test_fast_posture_solution_never_exceeds_individual_urdf_joint_rates():
    from flower_posture import ArmPosture
    from flower_redundancy import solve_posture,task_geometry
    model=ArmPosture((Path.home()/'cogrobo_proj/strawberry_sim_ws/vr_preview/robot_description.urdf').read_text())
    q=(.3609258,.91768717,-.9484065,2.0581663,-.5754394,.3998946,.3770358)
    state=dict(zip(model.names,q),torso_lift_joint=.25);offset=(.23995,0.,0.)
    p,axis,J,B=task_geometry(model,state,offset)
    result=solve_posture(model,state,offset,3.*B[0],(0.,0.,0.),max_joint_speed=2.35,joint_speed_scale=1.,max_angular_speed=2.)
    assert result is not None
    assert np.all(np.abs(result.velocities)<=model.velocity+1e-9)


def publish_node(mode='assisted',diameter=.04):
    q=(0.,0.,0.,1.);node=SimpleNamespace(completed_workspace=None,
        lock=LockedFlower(7,Transform((0.,0.,0.),q),(0.,0.,1.),(0.,0.,.15),12.,diameter),
        actual_mode={'mode':mode,'pending':''},tip=Transform((0.,0.,.15),q),
        phase='ready',reason='',mode_enabled=False,owns_arm=False,session='',goal_id='',
        tip_frame='flower_contact_tip',tip_reference_frame='arm_tool_link',
        reference_from_tip=Transform((.23995,0.,0.),q),tip_distance=None,angle_error=None,
        state_pub=Mock(),get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=20_000_000_000)))
    return node


def published(node):
    FlowerMotionController.publish_state(node)
    return json.loads(node.state_pub.publish.call_args.args[0].data)


def test_hemisphere_is_visible_at_assisted_start_without_device_entry_or_trajectory():
    state=published(publish_node());w=state['workspace']
    assert w['visible'] and not w['entered'] and w['radius']==.04
    assert not state['hapticPrepared'] and not state['trajectoryActive']
    assert w['targetId']==7 and w['targetLastSeen']==12.


@pytest.mark.parametrize('mode,pending,diameter',[('manual','',.04),('autonomous','',.04),('assisted','manual',.04),('assisted','',0.)])
def test_workspace_preview_hides_for_other_modes_transition_or_invalid_diameter(mode,pending,diameter):
    node=publish_node(mode,diameter);node.actual_mode['pending']=pending
    assert published(node)['workspace'] is None


def test_unready_adapter_does_not_hide_the_early_simulation_workspace():
    node=publish_node();motion=published(node)
    # Use the real gateway state serializer with fresh motion and no haptic lease.
    now=time.monotonic();gateway=object.__new__(VrStateBridge)
    gateway.get_clock=node.get_clock;gateway.flowers=None;gateway.flowers_received_at=-100.
    gateway.motion=motion;gateway.motion_received_at=now;gateway.mode_state={'mode':'assisted'}
    gateway.assistance=None;gateway.assistance_at=-100.;gateway.vision=True;gateway.selected_flower_id=7
    gateway.selection_mode='manual';gateway.fixed_frame='gazebo_world'
    gateway.haptic_workspace=None;gateway.haptic_workspace_at=now
    assert gateway.flower_state()['workspace']['visible']


@pytest.mark.parametrize('hemisphere,speed,accepted',[(True,3.0,True),(True,3.001,False),(False,.30,False),(False,.15,True)])
def test_higher_operator_speed_requires_the_hemisphere_lease_at_both_input_gates(hemisphere,speed,accepted):
    now=time.monotonic();packet=dict(version=1,session='half',sequence=1,baseLinear=0.,baseAngular=0.,
        toolLinear=[0.,0.,0.],toolAngular=[0.,0.,0.],enabled=True,assisted=True,
        planeTarget=[0.,0.,.03],advance=0.,speed=speed,targetId=7,targetLastSeen=12.,hemisphereConstraint=hemisphere)
    gateway=object.__new__(VrStateBridge);gateway.command_session=None;gateway.command=None
    gateway.assisted_command=None;gateway.command_at=0.;gateway.motion=None;gateway.mode_state={'mode':'assisted'}
    gateway.accept_command(packet,('127.0.0.1',1234),now)
    node=object.__new__(AssistedController);node.mode={'mode':'assisted'};node.input=None
    node.on_input(String(data=json.dumps(dict(packet,receivedAt=now))))
    assert (gateway.assisted_command is not None)==accepted
    assert (node.input is not None)==accepted


@pytest.mark.parametrize('hemisphere,value,accepted',[(True,2.35,True),(True,2.351,False),(False,.70,False),(False,.35,True),(1,.35,False)])
def test_joint_gate_preserves_pc_bound_and_accepts_only_flagged_doubled_haptic_rates(hemisphere,value,accepted):
    p=dict(kind='joint',enabled=True,values=[value]*7,receivedAt=100.,generatedAt=100.,hemisphereConstraint=hemisphere)
    if accepted:assert decode_command(json.dumps(p),100.05)['values']==[value]*7
    else:
        with pytest.raises(ValueError):decode_command(json.dumps(p),100.05)
