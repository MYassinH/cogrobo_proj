"""Directional fixtures, contact barrier, rotation compensation and mode handoff."""
import math
from pathlib import Path
import sys
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from flower_assistance import AlignmentRecovery,ModeSwitch,assisted_velocity,cross,dot
from flower_geometry import rotate
from flower_motion import pointing_orientation

Q=pointing_orientation((0.,0.,0.,1.),(0.,0.,-1.))

def velocity(tip=(0.,0.,.15),cursor=None,advance=0.,q=Q):
    r=rotate(q,(.23995,0.,0.))
    wrist=tuple(p-v for p,v in zip(tip,r))
    return assisted_velocity(tip,wrist,q,(0.,0.,0.),(0.,0.,1.),cursor or tip,advance,.06)

def test_cursor_has_no_normal_translation_and_never_advances_without_z():
    linear,angular,feedback=velocity(cursor=(.02,.03,-100.))
    assert feedback['tipVelocity'][2]==pytest.approx(0.)
    assert math.hypot(*feedback['tipVelocity']) <= .06+1e-12

def test_away_motion_is_damped_but_motion_toward_line_is_fast():
    _,_,away=velocity(tip=(.05,0.,.15),cursor=(.15,0.,.15))
    _,_,toward=velocity(tip=(.05,0.,.15),cursor=(0.,0.,.15))
    assert away['tipVelocity'][0] == pytest.approx(.012)
    assert toward['tipVelocity'][0] == pytest.approx(-.06)

@pytest.mark.parametrize('distance',[.001,0.,-.01])
def test_inward_motion_stops_at_contact_margin_but_retreat_remains_available(distance):
    _,_,inward=velocity(tip=(0.,0.,distance),advance=1.)
    _,_,outward=velocity(tip=(0.,0.,distance),advance=-1.)
    assert inward['tipVelocity'][2]==0.
    assert outward['tipVelocity'][2] > .05

def test_close_inward_motion_slows_and_sideways_or_tilted_final_entry_is_blocked():
    _,_,far=velocity(advance=1.)
    _,_,near=velocity(tip=(0.,0.,.01),advance=1.)
    _,_,side=velocity(tip=(.02,0.,.05),advance=1.)
    _,_,tilted=velocity(tip=(0.,0.,.05),q=(0.,0.,0.,1.),advance=1.)
    assert 0 < -near['tipVelocity'][2] < .005 < -far['tipVelocity'][2]
    assert side['tipVelocity'][2]==tilted['tipVelocity'][2]==0.


def test_unaligned_coarse_repositioning_is_allowed_but_stops_before_final_zone():
    _,_,far=velocity(tip=(.03,0.,.15),q=(0.,0.,0.,1.),advance=1.)
    _,_,near=velocity(tip=(.03,0.,.051),q=(0.,0.,0.,1.),advance=1.)
    _,_,inside=velocity(tip=(.03,0.,.04),q=(0.,0.,0.,1.),advance=1.)
    assert far['tipVelocity'][2] < near['tipVelocity'][2] < 0.
    assert inside['tipVelocity'][2]==0.
    assert far['approachClearance']==.05


def test_retreat_does_not_fight_with_automatic_alignment():
    linear,angular,feedback=velocity(q=(0.,0.,0.,1.),advance=-1.)
    assert angular==(0.,0.,0.)
    assert linear==pytest.approx((0.,0.,.06))
    assert feedback['alignmentPaused']


def test_joint_limit_pauses_alignment_until_release_and_reengagement():
    recovery=AlignmentRecovery()
    assert recovery.update(True)
    recovery.note_status(5)
    assert not recovery.update(True)
    recovery.note_status(0)  # Do not chatter between alignment and halting.
    assert not recovery.update(True)
    assert recovery.update(False)
    assert recovery.update(True)

def test_alignment_rotation_compensates_wrist_to_hold_actual_fingertip():
    q=(0.,0.,0.,1.)
    linear,omega,feedback=velocity(q=q)
    tip_motion=tuple(v+r for v,r in zip(linear,cross(omega,rotate(q,(.23995,0.,0.)))))
    assert math.hypot(*omega)>0
    assert tip_motion==pytest.approx((0.,0.,0.),abs=1e-10)

def test_mode_switch_waits_for_stop_servo_and_quiet_period_and_does_not_start_auto():
    mode=ModeSwitch()
    mode.request('assisted',10.)
    assert not mode.advance(10.1,False,True)
    assert not mode.advance(11.,True,True)
    assert not mode.advance(11.,False,False)
    assert mode.advance(11.,False,True) and mode.mode=='assisted'
    mode.request('autonomous',12.)
    assert mode.advance(13.,False,True)
    assert not mode.start_autonomous
    with pytest.raises(ValueError):mode.request('bad',14.)


def test_assisted_controller_rejects_queued_old_operator_input():
    import json,time
    from std_msgs.msg import String
    from flower_assisted_controller import AssistedController
    node=object.__new__(AssistedController)
    node.mode={'mode':'assisted','pending':''};node.input=None
    command={'enabled':True,'planeTarget':[0.,0.,.15],'advance':1.,'speed':.03,
             'targetId':7,'targetLastSeen':100.,'receivedAt':time.monotonic()-1.}
    node.on_input(String(data=json.dumps(command)))
    assert node.input is None
    command['receivedAt']=time.monotonic()
    node.on_input(String(data=json.dumps(command)))
    assert node.input['advance']==1.
