"""Tests of the gap kept from obstacles."""

import numpy as np
import pytest

from stretch_grasp_nodes.clearance import clearance_ahead

FORWARD = (0.1, 0.0)


def table(x, n=50):
    """Points along the edge of a table `x` ahead."""
    return np.column_stack([np.full(n, x), np.linspace(-0.5, 0.5, n)])


def test_gap_ahead_of_the_base():
    assert clearance_ahead(table(0.75), FORWARD) == pytest.approx(0.5, abs=0.01)


def test_gap_ahead_of_the_gripper():
    assert clearance_ahead(table(0.75), FORWARD, (0.45, -0.09)) == pytest.approx(0.2, abs=0.01)


def test_ignores_what_it_is_not_driving_at():
    assert clearance_ahead(table(0.75), (-0.1, 0.0)) == np.inf   # backing away
    beside = table(0.3)[:, ::-1]
    assert clearance_ahead(beside[abs(beside[:, 0]) < 0.1], FORWARD) == np.inf
    assert clearance_ahead(table(0.75), (0.0, 0.0)) == np.inf


def test_ignores_the_robot_itself_and_noise():
    body = np.array([[0.2, 0.0], [0.35, -0.08], [0.4, -0.08], [0.2, 0.1], [0.1, 0.1]])
    assert clearance_ahead(body, FORWARD, (0.45, -0.09)) == np.inf
    assert clearance_ahead(table(0.6)[:3], FORWARD) == np.inf
    assert clearance_ahead(np.empty((0, 2)), FORWARD) == np.inf
