"""Tests of pre-grasp planning against the robot's own forward kinematics."""

import math

import numpy as np
import pytest

from stretch4_kinematics import StretchJointPositions

from stretch_grasp_nodes.geometry import compose_2d
from stretch_grasp_nodes.planner import GRASP_FRAME, PlanningError, PregraspPlanner


@pytest.fixture(scope='module')
def planner():
    # The nominal URDF, so the result does not depend on the robot the tests run on.
    return PregraspPlanner(use_calibrated_urdf=False)


@pytest.mark.parametrize('target, drives', [
    ((0.85, 0.0, 0.8), False),
    ((1.1, 0.0, 0.8), True),     # in reach, but only with the arm almost fully extended
    ((-0.8, 0.2, 0.9), False),   # behind the robot
    ((2.5, 1.0, 0.75), True),
    ((1.5, -1.0, 0.05), True),   # on the floor
    ((-2.0, -1.0, 1.1), True),
])
def test_gripper_points_at_the_target(planner, target, drives):
    plan = planner.plan(target)
    assert plan.drives == drives
    assert plan.joints['arm'] <= 0.33  # room left to close in on the object
    if drives:
        assert plan.joints['arm'] == pytest.approx(0.275, abs=0.02)
    grasp = planner.kinematics.forward(StretchJointPositions(**plan.joints), GRASP_FRAME)
    x, y, _ = compose_2d(plan.base, (grasp.translation[0], grasp.translation[1], 0.0))
    position = np.array([x, y, grasp.translation[2]])
    c, s = math.cos(plan.base[2]), math.sin(plan.base[2])
    forward = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ grasp.rotation[:, 0]
    assert position + planner.standoff * forward == pytest.approx(target, abs=0.01)
    assert position[2] > 0.0


def test_unreachable_targets(planner):
    for target in [(1.0, 0.0, 2.5), (0.1, 0.1, 0.5), (math.nan, 0.0, 0.5)]:
        with pytest.raises(PlanningError):
            planner.plan(target)
