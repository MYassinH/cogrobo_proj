"""Local roll kinematics, joint clearance, tip preservation and collision approval."""
import sys
import time
from concurrent.futures import Future
from pathlib import Path
from unittest.mock import Mock
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from flower_posture import ArmPosture
from flower_geometry import Transform
from flower_assisted_controller import AssistedController

URDF=Path(__file__).resolve().parents[3]/'vr_preview/robot_description.urdf'
STUCK=(.3609258,.91768717,-.9484065,2.0581663,-.5754394,.3998946,.3770358)


@pytest.fixture
def model():return ArmPosture(URDF.read_text())


def positions(model,q=STUCK):return dict(zip(model.names,q),torso_lift_joint=.25)


def test_jacobian_matches_independent_finite_differences(model):
    state=positions(model);T,J=model.pose(state)
    for i,name in enumerate(model.names):
        shifted=dict(state);shifted[name]+=1e-6
        after,_=model.pose(shifted)
        assert (after[:3,3]-T[:3,3])/1e-6==pytest.approx(J[:3,i],abs=1e-6)
        delta=after[:3,:3]@T[:3,:3].T
        angular=np.array([delta[2,1]-delta[1,2],delta[0,2]-delta[2,0],delta[1,0]-delta[0,1]])/(2e-6)
        assert angular==pytest.approx(J[3:,i],abs=1e-6)


def test_model_retains_servo_soft_limit_margin(model):
    assert model.upper[1]==pytest.approx(.920830782496456)
    assert model.upper[5]==pytest.approx(1.2937166941154068)


def test_roll_choice_improves_clearance_in_reported_stuck_pose(model):
    choices=model.choices(positions(model),(.23995,0.,0.),(0.,0.,0.),(.1,0.,.1))
    assert choices and abs(choices[0].rate)>.001
    assert choices[0].margin_after>choices[0].margin_before+.01
    assert choices[0].tip_error<.001
    assert abs(choices[0].rate)<=.12
    # Coupled posture change reaches the shoulder/elbow, not just the last wrist.
    assert np.max(np.abs(choices[0].path[-1][:4]-choices[0].joints[:4]))>.001


def test_impossible_pointing_preview_selects_roll_without_blocking_translation(model):
    choices=model.choices(positions(model),(.23995,0.,0.),(0.,0.,0.),(0.,.2,0.))
    assert choices and choices[0].scale<1.
    assert choices[0].margin_after>choices[0].margin_before


@pytest.mark.parametrize('v',[(0.,0.,0.),(.005,0.,0.),(0.,0.,-.005)])
def test_all_proposed_short_paths_preserve_tip_and_joint_margins(model,v):
    state=positions(model);q=np.array([state[n] for n in model.names])
    choices=model.choices(state,(.23995,0.,0.),v,(.05,.02,.04))
    assert choices
    for choice in choices:
        assert choice.tip_error<=.001
        for step in choice.path:
            assert np.all(step>=model.lower-1e-6)
            assert np.all(step<=model.upper+1e-6)
        assert choice.margin_after>=0.
