"""Cylinder command, velocity and nonlinear joint-step enforcement."""
import math
from pathlib import Path
import sys
import numpy as np
import pytest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'haptic'))
sys.path.insert(0,str(Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'))
from policy import cylinder_command,cylinder_control_radius,flower_axes,dot
from flower_assistance import cylinder_velocity,assisted_velocity
from flower_posture import ArmPosture
from flower_redundancy import solve_posture,task_geometry,limit_approved_velocity

@pytest.mark.parametrize('normal',[(1.,0.,0.),(0.,0.,1.),(.6,0.,.8)])
def test_goal_is_inside_flower_normal_cylinder_without_changing_axial_demand(normal):
    right,up,n=flower_axes(normal);center=(.2,-.3,.4)
    goal=[c+.08*a+.06*r+.08*u for c,a,r,u in zip(center,n,right,up)]
    target={'position':center,'normal':normal};command={'planeTarget':goal,'advance':.7,'targetId':7}
    result=cylinder_command(command,target,.025)
    delta=[p-c for p,c in zip(result['planeTarget'],center)];axial=dot(delta,n)
    radial=math.hypot(*(v-axial*a for v,a in zip(delta,n)))
    assert axial==pytest.approx(.08) and radial==pytest.approx(cylinder_control_radius(.025))
    assert result['advance']==.7 and result['cylinderConstraint'] is True
    assert command['planeTarget']==goal and 'cylinderConstraint' not in command

@pytest.mark.parametrize('normal',[(1.,0.,0.),(0.,0.,1.),(.6,0.,.8)])
def test_velocity_step_stays_inside_and_preserves_inward_and_retreat(normal):
    right,up,n=flower_axes(normal);radius=.025;center=(.2,.3,.4)
    for axial_speed in (-.02,.02):
        tip=[c+.1*a+.0249*r for c,a,r in zip(center,n,right)]
        requested=[axial_speed*a+.04*r+.02*u for a,r,u in zip(n,right,up)]
        velocity=cylinder_velocity(tip,center,n,requested,radius)
        end=[p+.25*v-c for p,v,c in zip(tip,velocity,center)];axial=dot(end,n)
        assert math.hypot(*(v-axial*a for v,a in zip(end,n)))<=radius+1e-12
        assert dot(velocity,n)==pytest.approx(axial_speed)
        assert math.hypot(*velocity)<=math.hypot(*requested)+1e-12

def test_at_wall_outward_stops_while_inward_recovery_is_available():
    out=cylinder_velocity((.025,0.,.1),(0.,0.,0.),(0.,0.,1.),(.06,0.,-.02),.025)
    back=cylinder_velocity((.025,0.,.1),(0.,0.,0.),(0.,0.,1.),(-.03,0.,-.02),.025)
    assert out[0]<=1e-12 and out[2]==pytest.approx(-.02)
    assert back[0]<-.02

def test_controller_default_stays_soft_but_opt_in_stops_at_wall():
    kwargs=dict(tip=(.025,0.,.1),wrist=(.025,0.,.1),wrist_q=(0.,0.,0.,1.),center=(0.,0.,0.),
                normal=(0.,0.,1.),cursor=(.1,0.,.1),advance=0.,speed=.06)
    _,_,soft=assisted_velocity(**kwargs)
    _,_,hard=assisted_velocity(**kwargs,cylinder_constraint=True)
    assert soft['tipVelocity'][0]>.05 and hard['tipVelocity'][0]<=1e-12
    assert not soft['cylinderConstraint'] and hard['cylinderConstraint']

@pytest.mark.parametrize('radius',[.015,.025])
def test_posture_and_stale_approved_ray_check_actual_tip_fk(radius):
    workspace=Path.home()/'cogrobo_proj/strawberry_sim_ws'
    model=ArmPosture((workspace/'vr_preview/robot_description.urdf').read_text())
    q=(.3609258,.91768717,-.9484065,2.0581663,-.5754394,.3998946,.3770358)
    state=dict(zip(model.names,q),torso_lift_joint=.25);offset=(.23995,0.,0.)
    p,a,J,B=task_geometry(model,state,offset);n=-a;outward=B[0]
    center=p-.15*n-(radius-.00005)*outward;wanted=.06*outward-.01*n
    original=solve_posture(model,state,offset,wanted,(0.,0.,0.))
    constrained=solve_posture(model,state,offset,wanted,(0.,0.,0.),cylinder=(n,center,radius))
    assert original is not None and constrained is not None
    dq,factor=limit_approved_velocity(model,state,offset,original.velocities,wanted,(0.,0.,0.),n,center,radius,.002,cylinder_radius=radius)
    for candidate in list(constrained.path)+[np.asarray(q)+t*dq for t in (.025,.05,.1,.15)]:
        step=dict(state);step.update(zip(model.names,candidate));tip,_,_,_=task_geometry(model,step,offset)
        d=tip-center;radial=d-n*float(d@n)
        assert np.linalg.norm(radial)<=radius+1e-9
    assert 0.<=factor<=1.

def test_axial_approach_at_wall_recovers_tracking_reserve_without_locking_motion():
    velocity=cylinder_velocity((.02495,0.,.15),(0.,0.,0.),(0.,0.,1.),(0.,0.,-.02),.025)
    assert velocity[0]<0. and velocity[2]==pytest.approx(-.02)
    assert .02495+.25*velocity[0]<=.0245000001

@pytest.mark.parametrize('direction_index',[0,1])
def test_valid_planner_endpoint_outside_extra_margin_can_recover_gradually(direction_index):
    model=ArmPosture((Path.home()/'cogrobo_proj/strawberry_sim_ws/vr_preview/robot_description.urdf').read_text())
    q=(.7175557035,1.0208248844,-.9122849184,1.6082296371,-1.7365107670,1.1484759280,1.7533508810)
    positions=dict(zip(model.names,q),torso_lift_joint=.25);offset=(.23995,0.,0.)
    p,a,J,B=task_geometry(model,positions,offset);n=-a;center=p-.15*n
    result=solve_posture(model,positions,offset,.03*B[direction_index],(0.,0.,0.),cylinder=(n,center,.025))
    assert result is not None and np.linalg.norm(result.velocities)>.001
    assert result.velocities[1]<=1e-10
    for step in result.path:assert step[1]<=q[1]+1e-10

def test_zero_joint_roundoff_cannot_cancel_margin_recovery():
    model=ArmPosture((Path.home()/'cogrobo_proj/strawberry_sim_ws/vr_preview/robot_description.urdf').read_text())
    q=(.7175557035,1.0208248844,-.9122849184,1.6082296371,-1.7365107670,1.1484759280,1.7533508810)
    state=dict(zip(model.names,q),torso_lift_joint=.25);offset=(.23995,0.,0.)
    p,a,J,B=task_geometry(model,state,offset);_,wrist_J=model.pose(state)
    dq=np.array([.01,1e-15,0.,0.,0.,0.,0.]);wanted=J[:3]@dq;omega=wrist_J[3:]@dq
    result,factor=limit_approved_velocity(model,state,offset,dq,wanted,omega,-a,p+.15*a,.025,.002,cylinder_radius=.025)
    assert factor>0. and np.linalg.norm(result)>.001 and result[1]==0.

def test_preparation_joint_reserve_rejects_unusable_alignment_endpoint():
    from flower_motion_controller import haptic_joint_constraints,haptic_endpoint_safe
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    model=ArmPosture((Path.home()/'cogrobo_proj/strawberry_sim_ws/vr_preview/robot_description.urdf').read_text())
    constraints=haptic_joint_constraints(model,.02)
    assert [c.joint_name for c in constraints]==list(model.names)
    for i,c in enumerate(constraints):
        assert c.position-c.tolerance_below==pytest.approx(model.lower[i]+.02)
        assert c.position+c.tolerance_above==pytest.approx(model.upper[i]-.02)
    trajectory=RobotTrajectory();trajectory.joint_trajectory.joint_names=list(model.names)
    bad=[.7175557035,1.0208248844,-.9122849184,1.6082296371,-1.7365107670,1.1484759280,1.7533508810]
    good=[.6299963563,.8821637104,-1.1457647677,1.5816372578,1.1958950536,-1.1912957938,0.]
    trajectory.joint_trajectory.points=[JointTrajectoryPoint(positions=bad)]
    assert not haptic_endpoint_safe(model,trajectory)
    trajectory.joint_trajectory.points=[JointTrajectoryPoint(positions=good)]
    assert haptic_endpoint_safe(model,trajectory)

def test_haptic_connector_keeps_ik_goal_sampling_available():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from flower_motion_controller import FlowerMotionController
    from flower_geometry import Transform
    from moveit_msgs.msg import PositionConstraint
    model=ArmPosture((Path.home()/'cogrobo_proj/strawberry_sim_ws/vr_preview/robot_description.urdf').read_text())
    planner=Mock();planner.service_is_ready.return_value=True
    n=SimpleNamespace(planner=planner,haptic_preparing=True,haptic_connector_attempt=0,stage='positioning',
        haptic_joint_model=model,group='arm',base_frame='base_link',wrist_frame='arm_tool_link',
        world_from_base=Transform((0.,0.,0.),(0.,0.,0.,1.)),stage_goal=Transform((.6,.1,.8),(0.,0.,0.,1.)),
        wrist_from_tip=Transform((.24,0.,0.),(0.,0.,0.,1.)),queue=Mock(),connector_ready=Mock(),haptic_plane_constraint=Mock(return_value=PositionConstraint()))
    FlowerMotionController.plan_connector(n)
    request=planner.call_async.call_args.args[0].motion_plan_request
    constrained={c.joint_name for c in request.goal_constraints[0].joint_constraints}
    constrained.update(c.joint_name for c in request.path_constraints.joint_constraints)
    assert constrained and constrained<set(model.names)
    assert request.goal_constraints[0].position_constraints

@pytest.mark.parametrize('fault',['none','joints_stale','outside_joint_range','servo_off','automatic_mode','trajectory_owner','off_axis','not_normal'])
def test_already_aligned_handover_requires_measured_pose_and_existing_joint_limits(fault):
    from types import SimpleNamespace
    from bridge import HapticBridge
    model=SimpleNamespace(names=tuple(range(7)),lower=[-1.]*7,upper=[1.]*7)
    n=SimpleNamespace(joint_model=model,arm_joints=[0.]*7,arm_joints_at=10.,servo=True,servo_at=10.,
                      mode={'mode':'assisted'},mode_at=10.,motion={'trajectoryActive':False})
    tip=(.002,0.,.1);angle=.01;target={'normal':(0.,0.,1.),'position':(0.,0.,0.)}
    if fault=='joints_stale':n.arm_joints_at=9.
    elif fault=='outside_joint_range':n.arm_joints[0]=1.01
    elif fault=='servo_off':n.servo=False
    elif fault=='automatic_mode':n.mode['mode']='autonomous'
    elif fault=='trajectory_owner':n.motion['trajectoryActive']=True
    elif fault=='off_axis':tip=(.006,0.,.1)
    elif fault=='not_normal':angle=.05
    assert HapticBridge.aligned_handover_ready(n,target,tip,angle,10.) is (fault=='none')

def test_already_aligned_preparation_does_not_plan_or_move_the_tool():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from bridge import HapticBridge
    from policy import GuidanceStage
    n=SimpleNamespace(joint_model=SimpleNamespace(names=tuple(range(7)),lower=[-1.]*7,upper=[1.]*7),
        arm_joints=[0.]*7,arm_joints_at=10.,servo=True,servo_at=10.,mode={'mode':'assisted'},mode_at=10.,
        motion={'trajectoryActive':False},prepare_session=None,guidance=GuidanceStage(),prepare_pub=Mock())
    assert HapticBridge.prepare(n,{'normal':(0.,0.,1.),'position':(0.,0.,0.)},(.002,0.,.1),.01,10.)
    assert n.prepare_session is None and n.guidance.phase=='free';n.prepare_pub.publish.assert_not_called()
    HapticBridge.cancel_preparation(n)
    assert n.guidance.phase=='positioning';n.prepare_pub.publish.assert_not_called()
