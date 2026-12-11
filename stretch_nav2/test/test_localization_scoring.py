"""Unit tests for the localization helpers, and the synthetic room shared by localization tests."""
import math

import numpy as np
import pytest

from stretch_nav2.localization_scoring import (DistanceField, level_points, pose_sigmas,
                                               scan_to_points, transform_points)

RES = 0.05
ORIGIN = (-1.0, -2.0)
OCC = 100

# Laser: 360 deg, 720 beams, like a planar scan from the Stretch lidars.
ANGLE_MIN = -math.pi
ANGLE_INC = 2 * math.pi / 720
RANGE_MIN, RANGE_MAX = 0.1, 20.0

TRUE_POSE = (3.0, 2.0, 0.3)  # x, y, yaw in the map frame


def world_to_cell(x, y):
    return int((y - ORIGIN[1]) / RES), int((x - ORIGIN[0]) / RES)


def fill_box(grid, x0, y0, x1, y1, val=OCC):
    r0, c0 = world_to_cell(x0, y0)
    r1, c1 = world_to_cell(x1, y1)
    grid[r0:r1 + 1, c0:c1 + 1] = val


def make_grid():
    """10 m x 8 m room with interior clutter, walls 2 cells thick, unknown outside."""
    h, w = int(8.0 / RES), int(10.0 / RES)
    g = np.full((h, w), -1, dtype=np.int16)
    fill_box(g, 0.0, -1.0, 8.0, 5.0, val=0)          # free interior
    for x0, y0, x1, y1 in [
        (0.0, -1.0, 8.0, -0.95), (0.0, 4.95, 8.0, 5.0),  # bottom / top walls
        (0.0, -1.0, 0.05, 5.0), (7.95, -1.0, 8.0, 5.0),  # left / right walls
        (1.0, 0.5, 1.6, 1.1), (5.5, 3.2, 6.3, 3.6),      # boxes
        (4.8, -0.2, 5.0, 1.0), (1.5, 3.5, 3.0, 3.6),     # partition walls
        (6.5, 0.5, 6.7, 0.7), (2.2, 0.0, 2.4, 0.2),      # pillars
    ]:
        fill_box(g, x0, y0, x1, y1)
    return g


@pytest.fixture(scope='module')
def grid():
    return make_grid()


@pytest.fixture(scope='module')
def field(grid):
    return DistanceField(grid, RES, *ORIGIN, origin_yaw=0.0, occupied_thresh=65)


def raycast(grid, pose, step=RES / 4):
    """Ranges from pose (x, y, yaw) to the first occupied cell, laser frame = pose."""
    x, y, yaw = pose
    ranges = np.full(int(round(2 * math.pi / ANGLE_INC)), np.inf)
    h, w = grid.shape
    for i in range(ranges.size):
        a = yaw + ANGLE_MIN + i * ANGLE_INC
        ca, sa = math.cos(a), math.sin(a)
        r = RANGE_MIN
        while r < RANGE_MAX:
            row, col = world_to_cell(x + r * ca, y + r * sa)
            if not (0 <= row < h and 0 <= col < w):
                break
            if grid[row, col] >= 65:
                ranges[i] = r
                break
            r += step
    return ranges


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def test_distance_field_is_metric(field):
    # Cell 0.5 m right of the left wall's inner face.
    row, col = world_to_cell(0.55 + RES / 2, 2.0)
    assert field.dist_m[row, col] == pytest.approx(0.5, abs=RES)


def test_transform_points_applies_mount_offset():
    pts = transform_points([[1.0, 0.0]], (0.2, 0.1, 0.5), yaw_quat(math.pi / 2))
    assert pts[0] == pytest.approx([0.2, 1.1])


def test_level_points_undoes_heading():
    pts = np.array([[1.0, 0.0], [0.0, 2.0]])
    rel, yaw = level_points(pts, yaw_quat(0.7))
    assert yaw == pytest.approx(0.7)
    assert rel == pytest.approx(pts)


def test_level_points_applies_tilt():
    # Pitched 30 deg: a beam 1 m ahead lands cos(30) m ahead in the plane.
    pitch = math.radians(30)
    q = (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2))
    rel, yaw = level_points([[1.0, 0.0]], q)
    assert yaw == pytest.approx(0.0)
    assert rel[0] == pytest.approx([math.cos(pitch), 0.0])


def test_scan_filtering():
    # Too short, inf, nan and too long are dropped.
    ranges = [0.05, 1.0, np.inf, np.nan, 25.0, 2.0, 3.0, 4.0]
    assert len(scan_to_points(ranges, 0.0, 0.1, RANGE_MIN, RANGE_MAX)) == 4


def test_pose_sigmas():
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = 0.09, 0.16, 0.04
    assert pose_sigmas(cov) == pytest.approx((0.5, 0.2))  # sqrt(0.09 + 0.16), sqrt(0.04)
