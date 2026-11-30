"""1:1 camera mapping, time-correct velocity tracking and unchanged barriers."""
import json,math,sys,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
S=Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'
sys.path[:0]=[str(ROOT/'haptic'),str(S)]
from speed_follow import OperatorSpeed
from policy import Clutch,flower_axes
from bridge import HapticBridge
from flower_assistance import assisted_velocity
from flower_assisted_controller import AssistedController
from vr_state_bridge import VrStateBridge
from flower_workspace import contains
from std_msgs.msg import String


@pytest.mark.parametrize('normal',[(0.,0.,1.),(.6,0.,.8)])
@pytest.mark.parametrize('axis',[0,1,2])
def test_ten_mm_stroke_requests_exactly_ten_mm_and_inverse_geometry(normal,axis):
    c=Clutch(1.,.15);axes=flower_axes(normal)
    target={'id':7,'lastSeen':12.,'normal':normal,'position':[0.,0.,0.]}
    tip=tuple(.025*n for n in normal)
    s={'position_m':[.01,.02,.03],'buttons':0,'engaged':False,'calibrated':True}
    c.step(s,True,target,tip,axes);s['engaged']=True;c.step(s,True,target,tip,axes)
    s['position_m'][axis]+=.01
    goal=c.step(s,True,target,tip,axes)
    assert np.allclose(np.array(goal['planeTarget'])-tip,.01*np.array(axes[axis]))
    assert goal['speed']==.15
    g=c.geometry(target,tip,dict(line_tolerance=.025,contact_margin=.002,resistance_scale=.01,resistance_distance=.05,hemisphere_radius=.04))
    assert g['hemisphere_radius']==pytest.approx(.0385)
    assert g['contact_margin']==.002


def tracked_velocity(f,velocity,axes=np.eye(3),start=100.):
    result=None
    for i in range(31):result=f.velocity({'velocity_m_s':velocity},axes,1.,start+.02*i,.15)
    return np.array(result)


def test_velocity_matches_wall_speed_despite_slow_simulation_and_camera_rotation():
    f=OperatorSpeed(True)
    for i in range(41):f.observe_clock(99.+.02*i,10.+.01*i)
    assert f.simulation_rate==pytest.approx(.5)
    axes=np.array(((0.,-1.,0.),(0.,0.,1.),(-1.,0.,0.)))
    command=tracked_velocity(f,[.02,.01,-.01],axes)
    assert np.allclose(command*.5,np.array([.02,.01,-.01])@axes,atol=1e-9)


def test_high_operator_speed_is_bounded_and_handover_resets_old_velocity():
    f=OperatorSpeed(True);f.simulation_rate=.25
    assert np.linalg.norm(tracked_velocity(f,[.3,.2,-.3]))==pytest.approx(.15)
    f.reset()
    assert f.velocity({'velocity_m_s':[.1,0.,0.]},np.eye(3),1.,101.,.15)==[0.,0.,0.]
    assert np.linalg.norm(tracked_velocity(f,[0.,0.,0.],start=101.))<1e-10


def test_paused_or_restarted_simulation_cannot_replay_a_velocity():
    f=OperatorSpeed(True)
    for i in range(41):f.observe_clock(i*.02,12.)
    assert f.simulation_rate==0.
    assert tracked_velocity(f,[.03,0.,0.]).tolist()==[0.,0.,0.]
    f.observe_clock(1.,0.)
    assert len(f.clock_samples)==1 and f.last is None


def test_input_acknowledgement_includes_the_velocity_extension():
    sent=dict(enabled=True,targetId=7,targetLastSeen=12.,speed=.15,advance=0.,
              planeTarget=[0.,0.,.03],hemisphereConstraint=True,feedForwardVelocity=[.03,0.,0.])
    adapter=SimpleNamespace(observed=dict(sent),observed_at=100.,command_history=[(100.,sent)])
    assert HapticBridge.owns_input(adapter,100.01)
    adapter.observed['feedForwardVelocity']=[-.03,0.,0.]
    assert not HapticBridge.owns_input(adapter,100.01)


def response(**changes):
    p=(0.,0.,.04)
    args=dict(tip=p,wrist=p,wrist_q=(0.,0.,0.,1.),center=(0.,0.,0.),normal=(0.,0.,1.),
              cursor=p,advance=0.,speed=.15,hemisphere_radius=.08,
              feed_forward_velocity=(.08,0.,0.),measured_velocity=(.08,0.,0.))
    args.update(changes)
    return assisted_velocity(**args)[2]


def test_feed_forward_tracks_without_waiting_for_position_error():
    f=response()
    assert f['speedFollowing'] and f['maximumSpeed']==.15
    assert f['tipVelocity']==pytest.approx((.08,0.,0.))
    stopped=response(feed_forward_velocity=(0.,0.,0.),measured_velocity=(0.,0.,0.))
    assert stopped['tipVelocity']==pytest.approx((0.,0.,0.))
    catching=response(cursor=(.01,0.,.04),feed_forward_velocity=(0.,0.,0.),measured_velocity=(0.,0.,0.))
    assert catching['tipVelocity'][0]==pytest.approx(.04)


def test_ordinary_pc_assisted_retains_its_speed_and_advance_mechanism():
    f=response(hemisphere_radius=None,cursor=(.2,0.,.04),advance=-1.)
    assert not f['speedFollowing'] and f['maximumSpeed']==.06
    assert np.linalg.norm(f['tipVelocity'])<=.060000001
    assert f['tipVelocity'][2]>0.


@pytest.mark.parametrize('tip',[(0.,0.,.002),(.025,0.,.02),(0.,0.,.038)])
@pytest.mark.parametrize('velocity',[(.15,0.,0.),(0.,0.,-.15),(0.,0.,.15),(.08,.08,-.08)])
def test_faster_tracking_still_obeys_hemisphere_and_contact_plane(tip,velocity):
    f=response(tip=tip,wrist=tip,cursor=tip,hemisphere_radius=.04,
               feed_forward_velocity=velocity,measured_velocity=(0.,0.,0.))
    predicted=np.array(tip)+.25*np.array(f['tipVelocity'])
    assert contains(predicted,(0.,0.,0.),(0.,0.,1.),.0395,.002,tolerance=1e-9)
    assert np.linalg.norm(f['tipVelocity'])<=.150000001


def test_inward_speed_retains_stopping_reserve_and_near_flower_slowdown():
    f=response(tip=(0.,0.,.01),cursor=(0.,0.,.003),
               feed_forward_velocity=(0.,0.,-.15),measured_velocity=(0.,0.,0.))
    assert -.005<=f['tipVelocity'][2]<0.
    braking=response(tip=(0.,0.,.01),cursor=(0.,0.,.003),
               feed_forward_velocity=(0.,0.,-.15),measured_velocity=(0.,0.,-.08))
    assert braking['stoppingReserve']>.008
    assert braking['tipVelocity'][2]>=0.


@pytest.mark.parametrize('velocity,hemisphere,accepted',[
    ([.1,0.,0.],True,True),([0.,0.,0.],True,True),
    ([.1,0.,0.],False,False),([2.2,2.2,0.],True,False),([3.0,0.,0.],True,True),
    ([float('nan'),0.,0.],True,False),([True,0.,0.],True,False),
    ([0.,0.],True,False),('invalid',True,False)])
def test_both_protocol_gates_validate_the_bounded_hemisphere_only_extension(velocity,hemisphere,accepted):
    now=time.monotonic()
    packet=dict(version=1,session='speed-test',sequence=1,baseLinear=0.,baseAngular=0.,
                toolLinear=[0.,0.,0.],toolAngular=[0.,0.,0.],enabled=True,assisted=True,
                planeTarget=[0.,0.,.03],advance=0.,speed=.15,targetId=7,targetLastSeen=12.,
                hemisphereConstraint=hemisphere,feedForwardVelocity=velocity)
    gateway=object.__new__(VrStateBridge)
    gateway.command_session=None;gateway.command=None;gateway.assisted_command=None
    gateway.command_at=0.;gateway.motion=None;gateway.mode_state={'mode':'assisted','pending':''}
    gateway.accept_command(packet,('127.0.0.1',1234),now)
    assert (gateway.assisted_command is not None)==accepted
    node=object.__new__(AssistedController);node.mode={'mode':'assisted','pending':''};node.input=None
    node.on_input(String(data=json.dumps(dict(packet,receivedAt=now))))
    assert (node.input is not None)==accepted
    if accepted:
        assert node.input['feedForwardVelocity']==velocity
        assert gateway.assisted_command['feedForwardVelocity']==velocity
