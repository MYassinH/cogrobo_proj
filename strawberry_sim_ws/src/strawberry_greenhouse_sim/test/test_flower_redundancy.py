"""Five-DOF primary-task preservation, joint bounds and continuous posture motion."""
import json
import sys
from pathlib import Path
from concurrent.futures import Future
from unittest.mock import Mock
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from flower_posture import ArmPosture
from flower_redundancy import solve_posture,task_geometry,posture_cost,project_polygon
from flower_geometry import Transform
from flower_assisted_controller import AssistedController
from assisted_protocol import decode_command

STUCK=(.3609258,.91768717,-.9484065,2.0581663,-.5754394,.3998946,.3770358)
OFFSET=(.23995,0.,0.)

@pytest.fixture
def model():return ArmPosture((Path(__file__).resolve().parents[3]/'vr_preview/robot_description.urdf').read_text())

def state(model):return dict(zip(model.names,STUCK),torso_lift_joint=.25)


def test_null_motion_moves_elbow_and_shoulder_without_tip_or_pointing_motion(model):
    s=state(model);p,a,J,B=task_geometry(model,s,OFFSET)
    c=solve_posture(model,s,OFFSET,(0.,0.,0.),(0.,0.,0.),(-a,))
    assert c is not None and c.null_speed>.01
    assert np.linalg.norm(J@c.velocities)<1e-10
    assert abs(c.velocities[1])>.001 and abs(c.velocities[3])>.001
    assert c.margin>min(model.margins(np.array(STUCK)))
    assert c.tip_error<.0005 and c.pointing_error<.005


@pytest.mark.parametrize('v',[(.02,0.,0.),(0.,.02,0.),(0.,0.,-.02)])
def test_operator_direction_and_pointing_are_preserved_under_joint_bounds(model,v):
    s=state(model);p,a,J,B=task_geometry(model,s,OFFSET)
    w=np.array([.02,.03,-.01]);c=solve_posture(model,s,OFFSET,v,w,(-a,))
    assert c is not None
    assert J@c.velocities==pytest.approx(c.scale*np.r_[v,B@w],abs=1e-9)
    assert np.max(np.abs(c.velocities))<=.35+1e-9
    for q in c.path:
        assert np.all(q>=model.lower-1e-8) and np.all(q<=model.upper+1e-8)


def test_primary_task_and_null_space_have_two_independent_free_directions(model):
    _,_,J,_=task_geometry(model,state(model),OFFSET)
    assert J.shape==(5,7) and np.linalg.matrix_rank(J)==5
    N=np.linalg.svd(J,full_matrices=True)[2][5:].T
    assert N.shape==(7,2) and np.linalg.norm(J@N)<1e-10


def test_continuous_reconfiguration_reduces_cost_with_tip_and_axis_held(model):
    s=state(model);p0,a0,_,_=task_geometry(model,s,OFFSET);previous=np.zeros(7)
    before=posture_cost(model,s,OFFSET,(-a0,));q0=np.array(STUCK)
    for _ in range(160):
        p,a,J,B=task_geometry(model,s,OFFSET)
        w=3.*np.cross(a,a0)
        c=solve_posture(model,s,OFFSET,3.*(p0-p),w,(-a0,),previous=previous,dt=.025)
        assert c is not None
        q=np.array([s[n] for n in model.names])+.025*c.velocities
        s.update(zip(model.names,q));previous=c.velocities
    p,a,_,_=task_geometry(model,s,OFFSET)
    assert np.linalg.norm(q-q0)>.03
    assert np.linalg.norm(p-p0)<.0005
    assert np.degrees(np.arccos(np.clip(a@a0,-1.,1.)))<.2
    assert posture_cost(model,s,OFFSET,(-a0,))<before


def test_task_singularity_cannot_amplify_joint_velocity(model):
    s=state(model)
    c=solve_posture(model,s,OFFSET,(.06,0.,0.),(.2,0.,0.),singularity_lower=1.01,singularity_hard=2.)
    assert c is None or np.max(np.abs(c.velocities))<=.35+1e-9


def test_polygon_projection_respects_all_inequalities():
    A=np.array([[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]])
    assert project_polygon(A,np.ones(4),np.array([3.,.5]))==pytest.approx((1.,.5))
    assert project_polygon(np.array([[1.,0.],[-1.,0.]]),np.array([-1.,-1.]),np.zeros(2)) is None


@pytest.fixture
def controller(model):
    node=object.__new__(AssistedController);node.arm_model=model;node.joints=state(model);node.joints_at=100.
    node.posture_pending=None;node.posture_approved=None;node.posture_requested_at=-1.
    node.posture_report={};node.last_joint_velocity=[0.]*7;node.tip_hold=None;node.settings={'contact_margin':.002,'line_tolerance':.015}
    node.validity=Mock();node.validity.service_is_ready.return_value=True
    T,_=model.pose(node.joints)
    quaternion=(.2824169088973974,.3952609556197162,.1680576325999644,.8577680914188421)
    wrist=Transform(tuple(T[:3,3]),quaternion);p=T[:3,3]+T[:3,:3]@OFFSET;tip=Transform(tuple(p),quaternion)
    target={'id':7,'lastSeen':10.,'centerBase':list(p+.15*T[:3,0]),'normalBase':list(-T[:3,0])}
    command={'mouseActive':False,'advance':0.}
    return node,wrist,tip,target,command


def queries(node,valid):
    def response(_request):
        f=Future();f.set_result(Mock(valid=valid));return f
    node.validity.call_async.side_effect=response


def test_joint_motion_waits_for_collision_approval_and_holds_primary_task(controller):
    n,w,t,target,cmd=controller;queries(n,True)
    assert n.posture_joints((0.,0.,0.),(0.,0.,0.),w,t,OFFSET,target,100.,cmd)==[0.]*7
    dq=n.posture_joints((0.,0.,0.),(0.,0.,0.),w,t,OFFSET,target,100.05,cmd)
    assert np.linalg.norm(dq)>.01 and n.posture_report['postureActive']
    _,_,J,_=task_geometry(n.arm_model,n.joints,OFFSET)
    assert np.linalg.norm(J@dq)<1e-9


@pytest.mark.parametrize('cause',['collision','expired','target','gesture','joints'])
def test_stale_or_invalid_approval_cannot_move_joints(controller,cause):
    n,w,t,target,cmd=controller;queries(n,cause!='collision')
    n.posture_joints((0.,0.,0.),(0.,0.,0.),w,t,OFFSET,target,100.,cmd)
    now=100.05
    if cause=='expired':now=100.21
    elif cause=='target':target=dict(target,id=8)
    elif cause=='gesture':cmd=dict(cmd,advance=1.)
    elif cause=='joints':n.joints['arm_2_joint']-=.04
    result=n.posture_joints((0.,0.,0.),(0.,0.,0.),w,t,OFFSET,target,now,cmd)
    assert result==[0.]*7 and n.posture_approved is None


def test_stop_cancels_pending_checks(controller):
    n,w,t,target,cmd=controller;fs=[Future(),Future(),Future()];n.validity.call_async.side_effect=fs
    n.posture_joints((0.,0.,0.),(0.,0.,0.),w,t,OFFSET,target,100.,cmd);n.reset_posture()
    assert all(f.cancelled() for f in fs) and n.tip_hold is None


@pytest.mark.parametrize('bad',[
    {'values':[0.]*6}, {'values':[float('nan')]*7}, {'values':[True]*7},
    {'values':[.5]*7}, {'receivedAt':99.}, {'generatedAt':99.}, {'enabled':1}])
def test_atomic_protocol_rejects_malformed_or_old_joint_motion(bad):
    packet=dict(enabled=True,kind='joint',values=[.1]*7,receivedAt=100.,generatedAt=100.)
    packet.update(bad)
    with pytest.raises((ValueError,TypeError)):decode_command(json.dumps(packet),100.05)


def test_posture_preview_cannot_cross_the_flower_plane(model):
    s=state(model);p,a,J,B=task_geometry(model,s,OFFSET)
    first=solve_posture(model,s,OFFSET,(0.,0.,0.),(0.,0.,0.),(-a,))
    moved=dict(s);moved.update(zip(model.names,first.path[-1]));pp,_,_,_=task_geometry(model,moved,OFFSET)
    error=pp-p;normal=-error/np.linalg.norm(error);center=p-normal*(.002+1e-7)
    c=solve_posture(model,s,OFFSET,(0.,0.,0.),(0.,0.,0.),(-a,),plane=(normal,center,.002))
    for step in c.path:
        moved=dict(s);moved.update(zip(model.names,step));point,_,_,_=task_geometry(model,moved,OFFSET)
        assert (point-center)@normal>=.002-1e-9


def test_small_normal_hold_corrections_keep_full_gain_near_joint_limits(controller):
    n,w,t,target,cmd=controller
    n.validity.call_async.side_effect=[Future(),Future(),Future()]
    omega=np.array([.01,.02,0.]);offset=np.array(t.translation)-np.array(w.translation)
    n.posture_joints(tuple(-np.cross(omega,offset)),tuple(omega),w,t,OFFSET,target,100.,cmd)
    assert n.posture_pending['omega']==pytest.approx(omega)


def test_large_alignment_acquisition_preserves_translation_and_frees_joint(controller):
    n,w,t,target,cmd=controller
    n.validity.call_async.side_effect=[Future(),Future(),Future()]
    omega=np.array([0.,.2,0.]);v=np.array([.005,0.,0.]);offset=np.array(t.translation)-np.array(w.translation)
    cmd=dict(cmd,advance=1.)
    n.posture_joints(tuple(v-np.cross(omega,offset)),tuple(omega),w,t,OFFSET,target,100.,cmd)
    pending=n.posture_pending
    assert np.linalg.norm(pending['omega'])<.01
    assert pending['velocity']==pytest.approx(v)
    assert pending['solution'].velocities[1]<0.


def test_task_scale_search_handles_feasible_interval_that_excludes_zero():
    from flower_redundancy import maximal_task_scale
    N=np.zeros((7,2));N[1,0]=N[2,1]=1.
    primary=np.zeros(7);primary[0]=1.
    lower=np.full(7,-.1);upper=np.full(7,.1);lower[0]=.23;upper[0]=.68
    result=maximal_task_scale(N,primary,lower,upper,np.zeros(2))
    assert result is not None
    scale,z=result
    assert scale==pytest.approx(.68)
    assert np.all(scale*primary+N@z>=lower-1e-9)
    assert np.all(scale*primary+N@z<=upper+1e-9)


def test_acceleration_ramp_has_no_false_no_solution_frames(model):
    positions=dict(zip(model.names,(1.,.5,-.8,1.4,-.7,.6,.3)),torso_lift_joint=.25)
    _,axis,J,B=task_geometry(model,positions,OFFSET)
    v=B[0]*.04;previous=np.zeros(7)
    for _ in range(60):
        solution=solve_posture(model,positions,OFFSET,v,(0.,0.,0.),(-axis,),previous=previous)
        assert solution is not None and np.linalg.norm(solution.velocities)>1e-5
        assert solution.task_error<1e-8
        previous=solution.velocities


@pytest.mark.parametrize('decay',[0.,3.])
def test_changing_cursor_commands_do_not_insert_zero_frames(controller,decay):
    from flower_redundancy import pointing_basis
    n,w,t,target,cmd=controller;queries(n,True)
    axis=task_geometry(n.arm_model,n.joints,OFFSET)[1];tangent=pointing_basis(axis)[0]
    cmd=dict(cmd,mouseActive=True);output=[]
    for i in range(30):
        now=100.+i*.05;n.joints_at=now
        v=tangent*.02*np.exp(-decay*i*.05)
        dq=n.posture_joints(tuple(v),(0.,0.,0.),w,t,OFFSET,target,now,cmd)
        output.append(np.linalg.norm(dq))
    assert min(output[1:])>1e-6


def test_latest_outward_cap_applies_to_cached_joint_command(model):
    from flower_redundancy import limit_approved_velocity,pointing_basis
    s=state(model);p,a,J,B=task_geometry(model,s,OFFSET);outward=pointing_basis(a)[0]
    old=np.linalg.pinv(J)@np.r_[outward*.03,0.,0.]
    center=p+.15*a-.03*outward
    dq,factor=limit_approved_velocity(model,s,OFFSET,old,outward*.005,(0.,0.,0.),-a,center,.015,.002)
    assert 0.<factor<1.
    assert float((J[:3]@dq)@outward)<=.0051+1e-10
    stopped,_=limit_approved_velocity(model,s,OFFSET,old,-outward*.005,(0.,0.,0.),-a,center,.015,.002)
    assert np.linalg.norm(stopped)==0.


def test_cached_inward_motion_stops_at_flower_margin(model):
    from flower_redundancy import limit_approved_velocity
    s=state(model);p,a,J,B=task_geometry(model,s,OFFSET)
    old=np.linalg.pinv(J)@np.r_[a*.005,0.,0.];normal=-a;center=p-normal*.002
    dq,factor=limit_approved_velocity(model,s,OFFSET,old,a*.005,(0.,0.,0.),normal,center,.015,.002)
    assert np.linalg.norm(dq)<1e-10
