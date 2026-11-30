"""Robot-eye movement axes, handedness, inverse forces and activation stability."""
import json,math,sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
W=Path.home()/'cogrobo_proj/strawberry_sim_ws'
sys.path[:0]=[str(ROOT/'haptic'),str(W/'src/strawberry_greenhouse_sim/scripts')]
from robot_view import RobotView
from policy import Clutch
from bridge import HapticBridge
from speed_follow import OperatorSpeed

URDF='''<robot name="camera"><link name="base_footprint"/><link name="yaw"/><link name="camera"/>
<joint name="head_1_joint" type="revolute"><parent link="base_footprint"/><child link="yaw"/><axis xyz="0 0 1"/></joint>
<joint name="head_2_joint" type="revolute"><parent link="yaw"/><child link="camera"/><axis xyz="0 1 0"/></joint></robot>'''
MOUNT={'link':'camera','forward':[1.,0.,0.],'up':[0.,0.,1.]}
IDENTITY=(0.,0.,0.,1.)


def test_front_view_right_up_and_push_depth_have_the_visible_signs():
    axes=RobotView(URDF,MOUNT).axes({'head_1_joint':0.,'head_2_joint':0.},IDENTITY)
    assert np.allclose(axes,((0.,-1.,0.),(0.,0.,1.),(-1.,0.,0.)))
    assert np.allclose(np.cross(axes[0],axes[1]),axes[2])


def test_head_pan_and_base_rotation_rotate_the_control_frame():
    model=RobotView(URDF,MOUNT)
    pan=model.axes({'head_1_joint':math.pi/2,'head_2_joint':0.},IDENTITY)
    base=model.axes({'head_1_joint':0.,'head_2_joint':0.},(0.,0.,math.sin(math.pi/4),math.cos(math.pi/4)))
    assert np.allclose(pan,base)
    assert np.allclose(pan[0],(1.,0.,0.))


def test_head_pitch_changes_both_screen_up_and_depth_without_roll():
    angle=.4;axes=RobotView(URDF,MOUNT).axes({'head_1_joint':0.,'head_2_joint':angle},IDENTITY)
    assert np.allclose(axes[1],(math.sin(angle),0.,math.cos(angle)))
    assert np.allclose(axes[2],(-math.cos(angle),0.,math.sin(angle)))


def test_camera_basis_projects_right_up_and_toward_camera_in_the_actual_unity_convention():
    # GreenhousePreview.ToUnity is (-ROS_Y, ROS_Z, ROS_X). Unity
    # LookRotation constructs right as cross(up,forward), unlike ROS.
    def unity(v):return np.array((-v[1],v[2],v[0]))
    model=RobotView(URDF,MOUNT)
    for yaw in (-.6,0.,.7):
        for pitch in (-.65,0.,.4):
            axes=model.axes({'head_1_joint':yaw,'head_2_joint':pitch},IDENTITY)
            up=unity(axes[1]);forward=-unity(axes[2]);right=np.cross(up,forward)
            camera=np.array([right,up,forward])
            projected=np.column_stack([camera@unity(a) for a in axes])
            assert np.allclose(projected,np.diag([1.,1.,-1.]))


def test_real_viewer_mount_matches_the_optical_camera_for_many_head_poses():
    urdf=(W/'vr_preview/robot_description.urdf').read_text()
    mount=json.loads((W/'vr_preview/Assets/Resources/tiago_visuals.json').read_text())['camera']
    view=RobotView(urdf,mount)
    optical=RobotView(urdf,{'link':mount['opticalFrame'],'forward':[0.,0.,1.],'up':[0.,-1.,0.]})
    for yaw in (-.6,0.,.5):
        for pitch in (-.65,0.,.4):
            state={name:0. for name in set(view.joint_names+optical.joint_names)}
            state.update(head_1_joint=yaw,head_2_joint=pitch)
            for base in (IDENTITY,(0.,0.,math.sin(.3),math.cos(.3))):
                a=view.axes(state,base);b=optical.axes(state,base)
                assert np.allclose(a,b,atol=1e-8)
                assert np.allclose(np.array(a)@np.array(a).T,np.eye(3),atol=1e-8)


@pytest.mark.parametrize('index',[0,1,2])
def test_device_strokes_follow_camera_axes_with_the_existing_1_5_gain(index):
    axes=RobotView(URDF,MOUNT).axes({'head_1_joint':.7,'head_2_joint':-.4},IDENTITY)
    c=Clutch(1.5,.06);target={'id':1,'lastSeen':12.,'position':[0.,0.,0.],'normal':[0.,0.,1.]};tip=(0.,0.,.025)
    sample={'position_m':[0.,0.,0.],'buttons':0,'engaged':False,'calibrated':True}
    c.step(sample,True,target,tip,axes);sample['engaged']=True;c.step(sample,True,target,tip,axes)
    sample['position_m'][index]=.01
    command=c.step(sample,True,target,tip,axes)
    assert np.allclose(np.array(command['planeTarget'])-tip,.015*np.array(axes[index]))
    assert command['speed']==.06
    limits={'line_tolerance':.025,'resistance_scale':.01,'resistance_distance':.05,'contact_margin':.002,'hemisphere_radius':.04}
    geometry=c.geometry(target,tip,limits)
    assert np.allclose(geometry['normal'],[np.dot(target['normal'],a) for a in axes])
    assert np.isclose(np.linalg.norm(geometry['normal']),1.)


def test_camera_frame_needs_fresh_joints_before_activation_and_stays_fixed_during_it():
    model=RobotView(URDF,MOUNT);c=Clutch()
    a=SimpleNamespace(movement_frame='robot-view',clutch=c,camera_model=model,camera_error=None,
                      camera_joints_at=99.9,camera_positions={'head_1_joint':0.,'head_2_joint':0.})
    axes=HapticBridge.device_axes(a,{},IDENTITY,100.)
    a.camera_joints_at=99.
    with pytest.raises(ValueError,match='fresh'):HapticBridge.device_axes(a,{},IDENTITY,100.)
    c.anchor=((0.,0.,0.),(0.,0.,.02),axes);a.camera_positions['head_1_joint']=1.
    assert HapticBridge.device_axes(a,{},IDENTITY,100.)==axes
    c.reset();a.camera_joints_at=100.
    assert not np.allclose(HapticBridge.device_axes(a,{},IDENTITY,100.),axes)


def test_missing_camera_geometry_cannot_silently_use_the_flower_frame():
    a=SimpleNamespace(movement_frame='robot-view',clutch=Clutch(),camera_model=None,camera_error='missing')
    with pytest.raises(ValueError,match='camera geometry'):HapticBridge.device_axes(a,{},IDENTITY,100.)


def test_missing_head_joint_never_defaults_to_a_straight_ahead_view():
    model=RobotView(URDF,MOUNT)
    with pytest.raises(KeyError):model.axes({'head_1_joint':0.},IDENTITY)


@pytest.mark.parametrize('index',[0,1,2])
def test_operator_direction_correction_matches_position_velocity_and_inverse_feedback(index):
    model=RobotView(URDF,MOUNT);positions={'head_1_joint':.4,'head_2_joint':-.5}
    direct=model.axes(positions,IDENTITY);clutch=Clutch(1.,.15)
    node=SimpleNamespace(movement_frame='robot-view',clutch=clutch,camera_model=model,
                         camera_positions=positions,camera_joints_at=100.,axis_signs=(-1.,-1.,-1.))
    axes=HapticBridge.device_axes(node,{},IDENTITY,100.)
    assert np.allclose(axes,-np.array(direct))
    target={'id':7,'lastSeen':12.,'position':[0.,0.,0.],'normal':[0.,0.,1.]};tip=(0.,0.,.025)
    sample={'position_m':[0.,0.,0.],'buttons':0,'engaged':False,'calibrated':True}
    clutch.step(sample,True,target,tip,axes);sample['engaged']=True;clutch.step(sample,True,target,tip,axes)
    sample['position_m'][index]=.01;sample['velocity_m_s']=[0.,0.,0.];sample['velocity_m_s'][index]=.02
    command=clutch.step(sample,True,target,tip,axes)
    assert np.allclose(np.array(command['planeTarget'])-tip,-.01*np.array(direct[index]))
    following=OperatorSpeed(True)
    for i in range(31):velocity=following.velocity(sample,axes,1.,100.+i*.02,.15)
    assert np.allclose(velocity,-.02*np.array(direct[index]),atol=1e-9)
    assert np.allclose(clutch.device_point(command['planeTarget']),sample['position_m'])
    limits=dict(line_tolerance=.025,contact_margin=.002,resistance_scale=.01,resistance_distance=.05,hemisphere_radius=.04)
    g=clutch.geometry(target,tip,limits)
    device_distance=np.dot(np.array(sample['position_m'])-g['center'],g['normal'])
    assert device_distance==pytest.approx(command['planeTarget'][2])
    node.axis_signs=(1.,1.,1.)
    assert HapticBridge.device_axes(node,{},IDENTITY,100.)==axes
