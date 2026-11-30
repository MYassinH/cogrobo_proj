"""Measured entry gates handover; Cartesian and FK guards protect the dome."""
import math,sys,time
from pathlib import Path
from types import SimpleNamespace
from dataclasses import replace
from unittest.mock import Mock,patch
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
S=Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'
sys.path[:0]=[str(S),str(ROOT/'haptic')]
from flower_motion import LockedFlower
from flower_geometry import Transform
from flower_motion_controller import FlowerMotionController
from flower_posture import ArmPosture
from flower_redundancy import solve_posture,task_geometry,limit_approved_velocity
from flower_assistance import assisted_velocity
from flower_workspace import entry_point,contains
from flower_workspace import flower_radius
from bridge import HapticBridge
from policy import GuidanceStage
from action_msgs.msg import GoalStatus


def prepared_node():
    n=object.__new__(FlowerMotionController)
    n.haptic_preparing=True;n.haptic_hemisphere=True;n.haptic_prepared=False;n.haptic_margin=.002
    n.lock=LockedFlower(7,Transform((0.,0.,0.),(0.,0.,0.,1.)),(0.,0.,1.),(0.,0.,.15),12.,.04)
    n.tip=Transform(n.lock.standoff,(0.,0.,0.,1.));n.wrist=n.tip;n.aligned_q=n.wrist.rotation
    n.stage='aligning';n.running=True;n.update_pose=Mock();n.release_arm=Mock();n.plan_stage=Mock()
    return n


def success():
    return SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,result=SimpleNamespace(error_code=SimpleNamespace(val=1)))


@pytest.mark.parametrize('diameter',[None,float('nan'),float('inf'),-.04,.3])
def test_invalid_sensor_size_is_publishable_as_unknown_but_never_enables_a_workspace(diameter):
    import json
    target=LockedFlower.make(7,Transform((0.,0.,0.),(0.,0.,0.,1.)),.15,12.,diameter).as_dict()
    json.dumps(target,allow_nan=False)
    assert target['diameter']==0.
    with pytest.raises(ValueError,match='diameter'):flower_radius(target)


def test_alignment_alone_does_not_handover_outside_the_hemisphere():
    n=prepared_node();n.execution_done(success())
    assert n.stage=='approaching' and not n.haptic_prepared
    n.plan_stage.assert_called_once();n.release_arm.assert_not_called()


def test_measured_entry_releases_trajectory_ownership_for_haptic_control():
    n=prepared_node();point=entry_point(n.lock.as_dict(),.002)
    n.lock=replace(n.lock,standoff=point);n.tip=Transform(point,n.wrist.rotation);n.stage='approaching'
    n.execution_done(success())
    assert n.haptic_prepared and n.phase=='prepared' and not n.running
    n.release_arm.assert_called_once()


def test_false_success_outside_the_hemisphere_cannot_handover():
    n=prepared_node();n.stage='approaching'
    with pytest.raises(ValueError,match='hemisphere'):n.finish_haptic_prepare()
    assert not n.haptic_prepared;n.release_arm.assert_not_called()


def test_adapter_requires_measured_entry_even_if_controller_claims_prepared():
    a=SimpleNamespace(hemisphere=True,prepare_session='a'*32,prepare_started=99.,prepare_pub=Mock(),
        motion={'hapticPreparationSession':'a'*32,'hapticPrepared':True,'trajectoryActive':False,'phase':'prepared'},
        guidance=GuidanceStage(),servo=True,servo_at=100.,limits={'contact_margin':.002})
    t={'id':7,'lastSeen':12.,'normal':[0.,0.,1.],'position':[0.,0.,0.],'diameter':.04,'standoff':[0.,0.,.15]}
    assert not HapticBridge.prepare(a,t,(0.,0.,.15),.02,100.)
    t['standoff']=list(entry_point(t,.002))
    assert HapticBridge.prepare(a,t,t['standoff'],.02,100.)


def test_full_curved_workspace_replaces_the_old_25mm_cylinder():
    _,_,f=assisted_velocity(tip=(.03,0.,.01),wrist=(.03,0.,.01),wrist_q=(0.,0.,0.,1.),
        center=(0.,0.,0.),normal=(0.,0.,1.),cursor=(.035,0.,.01),advance=0.,speed=.06,
        hemisphere_radius=.04)
    assert f['hemisphereConstraint'] and not f['cylinderConstraint']
    assert f['lineTolerance']>.038 and f['tipVelocity'][0]>0.
    endpoint=np.array([.03,0.,.01])+.25*np.array(f['tipVelocity'])
    assert contains(endpoint,(0.,0.,0.),(0.,0.,1.),.04,.002)


@pytest.mark.parametrize('speed',[.06,.15,.30])
def test_actual_joint_fk_and_approved_commands_cannot_leave_the_curved_cap(speed):
    model=ArmPosture((Path.home()/'cogrobo_proj/strawberry_sim_ws/vr_preview/robot_description.urdf').read_text())
    q=(.3609258,.91768717,-.9484065,2.0581663,-.5754394,.3998946,.3770358)
    state=dict(zip(model.names,q),torso_lift_joint=.25);offset=(.23995,0.,0.)
    p,axis,J,B=task_geometry(model,state,offset);normal=-axis;radius=.04;h=.02
    center=p-h*normal-math.sqrt((radius-.00005)**2-h*h)*B[0]
    wanted=speed*B[0]+.01*normal
    limits=dict(max_joint_speed=.70,joint_speed_scale=.6) if speed==.30 else {}
    original=solve_posture(model,state,offset,wanted,(0.,0.,0.),**limits)
    constrained=solve_posture(model,state,offset,wanted,(0.,0.,0.),hemisphere=(normal,center,radius,.002),**limits)
    assert original is not None and constrained is not None
    dq,factor=limit_approved_velocity(model,state,offset,original.velocities,wanted,(0.,0.,0.),
        normal,center,.025,.002,hemisphere_radius=radius)
    for candidate in list(constrained.path)+[np.asarray(q)+t*dq for t in (.025,.05,.1,.15)]:
        step=dict(state);step.update(zip(model.names,candidate));tip,_,_,_=task_geometry(model,step,offset)
        assert contains(tip,center,normal,radius,.002,tolerance=1e-8)
    assert 0.<=factor<=1.


@pytest.mark.parametrize('stand_off,accepted',[(.05,True),(.168,False)])
def test_connector_budget_includes_the_unmodified_slow_entry_before_execution(stand_off,accepted):
    from geometry_msgs.msg import PoseStamped
    pose=PoseStamped();pose.pose.position.z=stand_off;pose.pose.orientation.w=1.
    future=Mock();future.result.return_value=SimpleNamespace(error_code=SimpleNamespace(val=1),pose_stamped=[pose])
    lock=LockedFlower(7,Transform((0.,0.,0.),(0.,0.,0.,1.)),(0.,0.,1.),(0.,0.,stand_off),12.,.04)
    duration=SimpleNamespace(sec=37,nanosec=0)
    trajectory=SimpleNamespace(joint_trajectory=SimpleNamespace(points=[SimpleNamespace(time_from_start=duration)]))
    n=SimpleNamespace(retime_jobs=[future],reference_from_tip=Transform((0.,0.,0.),(0.,0.,0.,1.)),
        haptic_preparing=True,haptic_hemisphere=True,haptic_margin=.002,lock=lock,
        tip=Transform(lock.standoff,(0.,0.,0.,1.)),world_from_base=Transform((0.,0.,0.),(0.,0.,0.,1.)),
        stage='positioning',final_speed=.005,speed=.03,retime_trajectory=trajectory,prepare_execution=Mock(),
        haptic_candidates=[object()],haptic_wall_start=20.,haptic_clock_start=0.,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=40_000_000_000)),
        haptic_route={},haptic_candidate=SimpleNamespace(distance=stand_off),motion_started=0.,motion_timeout=180.,
        reject_haptic_candidate=Mock())
    with patch('flower_motion_controller.time.monotonic',return_value=100.),patch('flower_motion_controller.scale_trajectory_from_tip',return_value=trajectory):
        FlowerMotionController.retiming_ready(n)
    if accepted:n.prepare_execution.assert_called_once();n.reject_haptic_candidate.assert_not_called()
    else:n.prepare_execution.assert_not_called();n.reject_haptic_candidate.assert_called_once()
    assert n.motion_timeout==180. and n.final_speed==.005
