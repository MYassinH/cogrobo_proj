"""Directional resistance, sampled tip boundary, PID tracking and B alignment."""
import math
from pathlib import Path
import random
import sys
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from flower_assistance import AlignmentRecovery,CursorPID,ModeSwitch,assisted_velocity,cross,dot
from flower_geometry import rotate
from flower_motion import pointing_orientation

Q=pointing_orientation((0.,0.,0.,1.),(0.,0.,-1.))


def velocity(tip=(0.,0.,.15),cursor=None,advance=0.,q=Q,**options):
    r=rotate(q,(.23995,0.,0.))
    wrist=tuple(p-v for p,v in zip(tip,r))
    return assisted_velocity(tip,wrist,q,(0.,0.,0.),(0.,0.,1.),
                             cursor if cursor is not None else tip,advance,.06,**options)


def test_cursor_has_no_normal_translation_and_never_advances_without_z():
    _,_,f=velocity(cursor=(.02,.03,-100.))
    assert f['tipVelocity'][2]==pytest.approx(0.)
    assert math.hypot(*f['tipVelocity'])<=.06+1e-12


@pytest.mark.parametrize('distance',[.15,.025,.005,.002,0.,-.01])
def test_lateral_resistance_is_present_at_every_axial_distance(distance):
    _,_,away=velocity(tip=(.05,0.,distance),cursor=(.15,0.,distance))
    _,_,toward=velocity(tip=(.05,0.,distance),cursor=(0.,0.,distance))
    assert 0<away['tipVelocity'][0]<.03
    assert toward['tipVelocity'][0]==pytest.approx(-.06)
    assert away['awayGain']==pytest.approx(toward['awayGain'])


@pytest.mark.parametrize('radius',[0.,.005,.025])
def test_line_tolerance_has_no_resistance_or_automatic_attraction(radius):
    _,_,f=velocity(tip=(radius,0.,.01),cursor=(radius+.03,0.,.01))
    assert f['awayGain']==1.
    _,_,idle=velocity(tip=(radius,0.,.01))
    assert idle['tipVelocity']==[0.,0.,0.]


def test_resistance_does_not_slow_motion_around_the_line():
    _,_,f=velocity(tip=(.05,0.,.01),cursor=(.05,.02,.01))
    assert f['tipVelocity']==pytest.approx((0.,.06,0.))


@pytest.mark.parametrize('distance',[.002,.001,0.,-.01])
def test_flower_plane_blocks_inward_but_preserves_retreat_and_mouse(distance):
    _,_,inward=velocity(tip=(0.,0.,distance),cursor=(.02,0.,distance),advance=1.)
    _,_,outward=velocity(tip=(0.,0.,distance),advance=-1.)
    assert inward['tipVelocity'][2]==0.
    assert inward['tipVelocity'][0]>.05
    assert outward['tipVelocity'][2]==pytest.approx(.06)


def test_inward_resistance_increases_smoothly_and_independently_of_alignment():
    previous=0.
    for d in [.002,.003,.005,.01,.02,.03,.04,.05,.052,.10]:
        _,_,f=velocity(tip=(.05,0.,d),q=(0.,0.,0.,1.),advance=1.)
        inward=-f['tipVelocity'][2]
        assert inward>=previous-1e-12
        if .002<d<.022: assert 0<inward<=.005
        assert f['approachClearance']==.002
        previous=inward
    assert previous==pytest.approx(.06)


def test_b_alignment_is_explicit_and_remains_active_during_retreat():
    _,off,_=velocity(q=(0.,0.,0.,1.),mouse_active=False)
    assert off==(0.,0.,0.)
    linear,on,f=velocity(q=(0.,0.,0.,1.),mouse_active=False,alignment_enabled=True)
    assert math.hypot(*on)>0
    assert f['tipVelocity']==[0.,0.,0.]
    _,retreat,f=velocity(q=(0.,0.,0.,1.),advance=-1.,alignment_enabled=True)
    assert math.hypot(*retreat)>0
    assert f['tipVelocity']==pytest.approx((0.,0.,.06))


def test_inward_speed_has_no_jump_at_near_cap_or_resistance_boundaries():
    for distance in [.002,.022,.052]:
        _,_,before=velocity(tip=(0.,0.,distance-1e-7),advance=1.)
        _,_,after=velocity(tip=(0.,0.,distance+1e-7),advance=1.)
        assert abs(before['tipVelocity'][2]-after['tipVelocity'][2])<1e-6


def test_alignment_rotation_compensates_wrist_to_hold_actual_fingertip():
    q=(0.,0.,0.,1.)
    linear,omega,_=velocity(q=q,alignment_enabled=True,mouse_active=False)
    tip_motion=tuple(v+r for v,r in zip(linear,cross(omega,rotate(q,(.23995,0.,0.)))))
    assert math.hypot(*omega)>0
    assert tip_motion==pytest.approx((0.,0.,0.),abs=1e-10)


def test_joint_limit_stays_latched_until_b_off_on_and_does_not_gate_translation():
    recovery=AlignmentRecovery()
    assert recovery.update(True)
    recovery.note_status(5)
    assert not recovery.update(True)
    recovery.note_status(0)
    assert not recovery.update(True)
    _,omega,f=velocity(tip=(.04,0.,.015),advance=1.,q=(0.,0.,0.,1.),
                       alignment_enabled=recovery.update(True))
    assert omega==(0.,0.,0.) and f['tipVelocity'][2]<0
    assert not recovery.update(False)
    assert recovery.update(True)


def test_pid_resets_on_mouse_release_even_with_b_enabled():
    pid=CursorPID(ki=.2)
    velocity(cursor=(.001,0.,.15),pid=pid)
    assert math.hypot(*pid.integral)>0
    _,_,f=velocity(cursor=(.1,0.,.15),pid=pid,mouse_active=False,alignment_enabled=True,
                   measured_velocity=(.01,0.,0.))
    assert f['tipVelocity']==[0.,0.,0.]
    assert pid.integral==(0.,0.,0.)


def test_pid_does_not_wind_up_at_speed_or_resistance_limits():
    pid=CursorPID(ki=1.)
    for _ in range(1000): velocity(cursor=(1.,0.,.15),pid=pid)
    assert pid.integral==(0.,0.,0.)
    for _ in range(1000): velocity(tip=(.03,0.,.15),cursor=(.031,0.,.15),pid=pid)
    assert pid.integral==(0.,0.,0.)


def test_pid_derivative_damps_measured_motion_without_cursor_derivative_kick():
    pid=CursorPID()
    assert pid.velocity((.01,0.,0.),(0.,0.,0.),.05,.06)[0]==pytest.approx(.04)
    assert pid.velocity((.01,0.,0.),(.02,0.,0.),.05,.06)[0]==pytest.approx(.038)


def test_measured_closing_speed_adds_stopping_reserve_but_never_blocks_retreat():
    _,_,slow=velocity(tip=(0.,0.,.03),advance=1.)
    _,_,fast=velocity(tip=(0.,0.,.03),advance=1.,measured_velocity=(0.,0.,-.06))
    _,_,retreat=velocity(tip=(0.,0.,.003),advance=-1.,measured_velocity=(0.,0.,-.06))
    assert fast['stoppingReserve']>.028
    assert fast['tipVelocity'][2]==0>slow['tipVelocity'][2]
    assert retreat['tipVelocity'][2]>.05


def test_closest_point_follows_axial_position_without_fixed_standoff():
    for d in [.15,.08,.01,-.01]:
        _,_,f=velocity(tip=(.03,.02,d))
        assert f['linePoint']==pytest.approx((0.,0.,d))
        assert math.dist((.03,.02,d),f['linePoint'])==pytest.approx(f['lateralError'])


def test_random_normals_preserve_boundary_and_finger_compensation():
    rng=random.Random(8491)
    for _ in range(400):
        n=[rng.uniform(-1,1) for _ in range(3)];length=math.hypot(*n);n=[v/length for v in n]
        center=[rng.uniform(-2,2) for _ in range(3)]
        tip=[c+rng.uniform(-.1,.1) for c in center]
        cursor=[t+rng.uniform(-.1,.1) for t in tip]
        q=pointing_orientation((0.,0.,0.,1.),[rng.uniform(-1,1) for _ in range(3)])
        offset=rotate(q,(.23995,0.,0.));wrist=[p-v for p,v in zip(tip,offset)]
        lin,omega,f=assisted_velocity(tip,wrist,q,center,n,cursor,1.,.06,True)
        v=[a+b for a,b in zip(lin,cross(omega,offset))]
        assert v==pytest.approx(f['tipVelocity'],abs=1e-12)
        assert math.hypot(*v)<=.06+1e-12
        assert math.hypot(*lin)<.15 and math.hypot(*omega)<=.20+1e-12
        s=dot([a-b for a,b in zip(tip,center)],n)
        if s>=.002: assert s+.05*dot(v,n)>=.002-1e-12
        else: assert dot(v,n)>=-1e-12


def test_long_held_z_never_crosses_boundary_in_sampled_velocity_model():
    p=[.04,0.,.15];pid=CursorPID();minimum=p[2]
    for _ in range(10000):
        _,_,f=velocity(tip=p,cursor=(.1,0.,p[2]),advance=1.,pid=pid,
                       q=(0.,0.,0.,1.))
        p=[a+.05*v for a,v in zip(p,f['tipVelocity'])]
        minimum=min(minimum,p[2])
    assert .002<=minimum<.0021
    assert f['awayGain']<.1  # Side resistance remains active at the boundary.


def test_mode_switch_waits_for_stop_servo_and_quiet_period_and_does_not_start_auto():
    mode=ModeSwitch();mode.request('assisted',10.)
    assert not mode.advance(10.1,False,True)
    assert not mode.advance(11.,True,True)
    assert not mode.advance(11.,False,False)
    assert mode.advance(11.,False,True) and mode.mode=='assisted'
    mode.request('autonomous',12.)
    assert mode.advance(13.,False,True) and not mode.start_autonomous
    with pytest.raises(ValueError):mode.request('bad',14.)


def test_assisted_controller_rejects_queued_old_operator_input():
    import json,time
    from std_msgs.msg import String
    from flower_assisted_controller import AssistedController
    node=object.__new__(AssistedController);node.mode={'mode':'assisted','pending':''};node.input=None
    command={'enabled':True,'planeTarget':[0.,0.,.15],'advance':1.,'speed':.03,
             'targetId':7,'targetLastSeen':100.,'receivedAt':time.monotonic()-1.}
    node.on_input(String(data=json.dumps(command)));assert node.input is None
    command.update(receivedAt=time.monotonic(),alignNormal=True,mouseActive=False)
    node.on_input(String(data=json.dumps(command)));assert node.input['alignNormal']
    assert node.input_at==command['receivedAt']
    for key in ['alignNormal','mouseActive']:
        invalid=dict(command);invalid[key]=1;node.input=None
        node.on_input(String(data=json.dumps(invalid)));assert node.input is None


def test_queued_b_alignment_packet_keeps_original_expiry(tick_controller):
    import json,time
    from std_msgs.msg import String
    node,_=tick_controller
    received=time.monotonic()-.15
    packet=dict(node.input,alignNormal=True,receivedAt=received)
    node.on_input(String(data=json.dumps(packet)))
    assert node.input_at==received
    # Advancing past the original receipt deadline must stop a B-only command.
    from unittest.mock import patch
    with patch('flower_assisted_controller.time.monotonic',return_value=received+.201):
        node.tick()
    assert not node.clutch.publish.call_args.args[0].data


@pytest.fixture
def tick_controller():
    """Exercise the actual controller tick with independently supplied TF geometry."""
    import time
    from unittest.mock import Mock
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    from flower_assisted_controller import AssistedController
    node=object.__new__(AssistedController)
    now=time.monotonic()
    node.mode={'mode':'assisted','pending':''};node.mode_at=now
    node.motion={'target':{'id':7,'lastSeen':10.,'locked':True,
                          'position':[0.,0.,0.],'normal':[0.,0.,1.]}}
    node.motion_at=now;node.scene_ready=True;node.scene_at=now
    node.servo_status=0;node.servo_status_at=now
    node.alignment_recovery=AlignmentRecovery();node.pid=CursorPID()
    node.arm_model=None;node.joints={};node.joints_at=0.
    node.posture_pending=None;node.posture_approved=None;node.posture_requested_at=-1.;node.posture_report={}
    node.last_joint_velocity=[0.]*7;node.tip_hold=None
    node.last_tip=None;node.last_tip_stamp=None;node.tip_velocity=(0.,0.,0.);node.settings={}
    node.input={'enabled':True,'targetId':7,'targetLastSeen':10.,'planeTarget':[0.,0.,.01],
                'advance':0.,'speed':.06,'mouseActive':False,'alignNormal':False}
    node.input['receivedAt']=now
    node.input_at=now;node.get_clock=lambda:Mock(now=lambda:Time(seconds=100))
    wrist=TransformStamped();wrist.header.stamp=Time(seconds=100).to_msg()
    wrist.transform.rotation.w=1.;wrist.transform.translation.x=-.23995;wrist.transform.translation.z=.01
    offset=TransformStamped();offset.transform.rotation.w=1.;offset.transform.translation.x=.23995
    base=TransformStamped();base.transform.rotation.w=1.
    node.buffer=Mock()
    node.buffer.lookup_transform.side_effect=lambda parent,child,*_: {
        ('gazebo_world','arm_tool_link'):wrist,('arm_tool_link','flower_contact_tip'):offset,
        ('gazebo_world','base_link'):base}[(parent,child)]
    node.twist=Mock();node.clutch=Mock();node.status=Mock();node.command_output=Mock()
    return node,wrist


def test_tick_b_alone_aligns_without_translation_and_off_disables_rotation(tick_controller):
    import json
    node,_=tick_controller
    node.input['alignNormal']=True;node.tick()
    command=node.twist.publish.call_args.args[0].twist
    feedback=json.loads(node.status.publish.call_args.args[0].data)
    assert math.hypot(command.angular.x,command.angular.y,command.angular.z)>0
    assert feedback['tipVelocity']==[0.,0.,0.]
    assert feedback['alignmentEnabled'] and node.clutch.publish.call_args.args[0].data
    node.input['alignNormal']=False;node.tick()
    command=node.twist.publish.call_args.args[0].twist
    assert command.angular.x==command.angular.y==command.angular.z==0.


@pytest.mark.parametrize('failure',['operator','mode','motion','scene','tf','target'])
def test_tick_freshness_failures_stop_output_and_reset_tracking(tick_controller,failure):
    from rclpy.time import Time
    node,wrist=tick_controller
    node.pid.integral=(.01,0.,0.)
    node.input.update(alignNormal=True,advance=1.)
    if failure=='operator':node.input_at-=1.
    elif failure=='mode':node.mode_at-=1.
    elif failure=='motion':node.motion_at-=1.
    elif failure=='scene':node.scene_at-=2.
    elif failure=='tf':wrist.header.stamp=Time(seconds=99).to_msg()
    else:node.input['targetId']=8
    node.tick()
    cmd=node.twist.publish.call_args.args[0].twist
    assert cmd.linear.x==cmd.linear.y==cmd.linear.z==0.
    assert cmd.angular.x==cmd.angular.y==cmd.angular.z==0.
    assert not node.clutch.publish.call_args.args[0].data
    assert node.pid.integral==(0.,0.,0.)


def test_tick_joint_limit_does_not_latch_out_continuous_optimizer(tick_controller):
    import json
    from std_msgs.msg import Int8
    node,_=tick_controller
    node.input.update(alignNormal=True,advance=1.)
    node.tick();node.on_servo_status(Int8(data=5));node.tick()
    feedback=json.loads(node.status.publish.call_args.args[0].data)
    assert not feedback['alignmentPaused']
    assert feedback['tipVelocity'][2]<0
    packet=json.loads(node.command_output.publish.call_args.args[0].data)
    assert packet['kind']=='joint'  # Remains in the same exclusively gated route.
    assert packet['values']==[0.]*7  # No model/collision lease in this fixture.


@pytest.mark.parametrize('radius,gain',[(.025,1.),(.03,.8),(.035,.5),(.04,1./3.25),(.05,1./7.25)])
def test_outward_resistance_is_stronger_immediately_outside_tolerance(radius,gain):
    _,_,away=velocity(tip=(radius,0.,.03),cursor=(radius+.1,0.,.03))
    _,_,toward=velocity(tip=(radius,0.,.03),cursor=(radius-.1,0.,.03))
    assert away['awayGain']==pytest.approx(gain)
    assert away['tipVelocity'][0]==pytest.approx(.06*gain)
    assert toward['tipVelocity'][0]==pytest.approx(-.06)
