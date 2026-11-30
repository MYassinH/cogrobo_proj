"""Normal preparation must prove endpoints/approaches and remain cancellable."""
import json
import math
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

ROOT=Path(__file__).resolve().parents[1]
SCRIPTS=Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'
sys.path.insert(0,str(SCRIPTS))
from flower_geometry import Transform,compose,rotate
from flower_motion import LockedFlower
from flower_motion_controller import FlowerMotionController
from flower_posture import ArmPosture
from flower_preparation import NormalCandidate,normal_candidates,standoff_options,initialize_preparation_worker,search_in_process


@pytest.fixture(scope='module')
def geometry():
    data=json.loads((ROOT/'tests/fixtures/assisted-normal-geometry.json').read_text())
    model=ArmPosture((SCRIPTS.parents[2]/'vr_preview/robot_description.urdf').read_text())
    root=Transform(tuple(data['root']['translation']),tuple(data['root']['rotation']))
    return data,model,root


def test_alternate_markers_stay_on_safe_side_and_preserve_requested_first():
    assert standoff_options(.17,.15,.002)[:2]==(.17,.15)
    assert .20 in standoff_options(.17,.15,.002)
    assert .25 in standoff_options(.17,.15,.002)
    assert standoff_options(.002,.15,.002)[0]==.15
    assert all(.05<=x<=.35 for x in standoff_options(-.1,.15,.002))
    with pytest.raises(ValueError):standoff_options(math.nan,.15,.002)


def test_cancelled_search_returns_without_any_robot_interface(geometry):
    data,model,root=geometry;stop=threading.Event();stop.set()
    with pytest.raises(ValueError,match='cancelled'):
        normal_candidates(model,data['positions'],data['offset'],root,data['center'],data['normal'],
                          data['requested'],data['preferred'],data['margin'],stop=stop)


def test_bounded_normal_search_satisfies_real_robot_geometry_and_joint_reserve(geometry):
    data,model,root=geometry
    result=normal_candidates(model,data['positions'],data['offset'],root,data['center'],data['normal'],
                             data['requested'],data['preferred'],data['margin'],budget=6.)
    assert result['candidates']
    for candidate in result['candidates']:
        state=dict(data['positions']);state.update(zip(model.names,candidate.joints));T,J=model.pose(state)
        tip_local=T[:3,3]+T[:3,:3]@np.asarray(data['offset'])
        world_tip=compose(root,Transform(tuple(tip_local),(0.,0.,0.,1.))).translation
        assert math.dist(world_tip,candidate.marker)<.00031
        assert min(model.margins(np.asarray(candidate.joints)))>=.01999
        axis=rotate(candidate.wrist.rotation,(1.,0.,0.))
        assert sum(a*(-n) for a,n in zip(axis,data['normal']))>math.cos(.0051)
        expected=np.asarray(data['center'])+candidate.distance*np.asarray(data['normal'])
        assert candidate.marker==pytest.approx(expected,abs=1e-10)
        assert candidate.condition<1e6


def test_unreachable_flower_search_is_bounded_and_returns_no_false_pose(geometry):
    data,model,root=geometry
    result=normal_candidates(model,data['positions'],data['offset'],root,(30.,30.,30.),(0.,0.,1.),.17,.15,.002,budget=.15)
    assert result['candidates']==[]
    assert result['seconds']<.75


def test_old_worker_generation_stays_cancelled_after_a_fresh_activation(geometry):
    data,model,root=geometry;generation=SimpleNamespace(value=2)
    initialize_preparation_worker(generation)
    try:
        with pytest.raises(ValueError,match='cancelled'):
            search_in_process(1,model,data['positions'],data['offset'],root,data['center'],data['normal'],
                              data['requested'],data['preferred'],data['margin'],budget=.1)
        generation.value=3
        with pytest.raises(ValueError,match='cancelled'):
            search_in_process(1,model,data['positions'],data['offset'],root,data['center'],data['normal'],
                              data['requested'],data['preferred'],data['margin'],budget=.1)
    finally:initialize_preparation_worker(None)


def test_spawned_worker_returns_serializable_geometry_and_honours_cancellation(geometry):
    from concurrent.futures import ProcessPoolExecutor
    import multiprocessing
    data,model,root=geometry;context=multiprocessing.get_context('spawn');generation=context.Value('Q',1)
    with ProcessPoolExecutor(max_workers=1,mp_context=context,initializer=initialize_preparation_worker,initargs=(generation,)) as pool:
        result=pool.submit(search_in_process,1,model,data['positions'],data['offset'],root,data['center'],data['normal'],
            data['requested'],data['preferred'],data['margin'],(),6.).result(timeout=25.)
        assert result['candidates']
        generation.value=2
        with pytest.raises(ValueError,match='cancelled'):
            pool.submit(search_in_process,1,model,data['positions'],data['offset'],root,data['center'],data['normal'],
                data['requested'],data['preferred'],data['margin'],(),1.).result(timeout=10.)


def trajectory(model,q):
    result=RobotTrajectory();result.joint_trajectory.joint_names=list(model.names)
    result.joint_trajectory.points=[JointTrajectoryPoint(positions=list(q)),JointTrajectoryPoint(positions=list(q))]
    return result


@pytest.mark.parametrize('fraction,invalid_joint',[(.8,False),(1.,True)])
def test_partial_or_joint_invalid_approach_never_starts_connector(geometry,fraction,invalid_joint):
    _,model,_=geometry;n=object.__new__(FlowerMotionController)
    q=(model.lower+model.upper)/2
    if invalid_joint:q[0]=model.upper[0]+.01
    n.haptic_joint_model=model;n.reject_haptic_candidate=Mock();n.planner=Mock()
    response=SimpleNamespace(error_code=SimpleNamespace(val=1),fraction=fraction,solution=trajectory(model,q))
    n.haptic_approach_ready(response)
    n.reject_haptic_candidate.assert_called_once();n.planner.call_async.assert_not_called()


def test_connector_failure_keeps_target_immutable_and_does_not_execute(geometry):
    _,model,_=geometry;n=object.__new__(FlowerMotionController)
    n.haptic_joint_model=model;n.reject_haptic_candidate=Mock();n.retime=Mock()
    n.lock=LockedFlower(4,Transform((.1,.2,.3),(0.,0.,0.,1.)),(0.,0.,1.),(.1,.2,.45),8.)
    locked=n.lock
    n.haptic_connector_ready(SimpleNamespace(motion_plan_response=SimpleNamespace(error_code=SimpleNamespace(val=-1),trajectory=RobotTrajectory())))
    assert n.lock is locked;n.reject_haptic_candidate.assert_called_once();n.retime.assert_not_called()


@pytest.mark.parametrize('offset,angle,accepted',[(0.,0.,True),(.02,0.,False),(0.,.1,False)])
def test_handover_uses_measured_endpoint_before_releasing_arm(offset,angle,accepted):
    n=object.__new__(FlowerMotionController);n.update_pose=Mock();n.release_arm=Mock()
    n.tip=Transform((.15,offset,0.),(0.,0.,0.,1.));n.wrist=Transform((0.,0.,0.),(0.,0.,math.sin(angle/2),math.cos(angle/2)))
    n.aligned_q=(0.,0.,0.,1.);n.lock=SimpleNamespace(standoff=(.15,0.,0.))
    n.haptic_prepared=False;n.running=True
    if accepted:
        n.finish_haptic_prepare();assert n.haptic_prepared;n.release_arm.assert_called_once()
    else:
        with pytest.raises(ValueError,match='endpoint'):n.finish_haptic_prepare()
        assert not n.haptic_prepared;n.release_arm.assert_not_called()


def test_exhausted_candidates_block_instead_of_reusing_a_previous_plan():
    n=object.__new__(FlowerMotionController);n.haptic_candidate_index=-1;n.haptic_candidates=[]
    n.execute=Mock();n.retime=Mock()
    with pytest.raises(ValueError,match='reposition'):n.try_next_haptic_candidate()
    n.execute.send_goal_async.assert_not_called();n.retime.assert_not_called()
