"""Unit tests for static global localization (coarse-to-fine search from one scan)."""
import math
import os

import cv2
import numpy as np
import pytest
import yaml

from stretch_nav2.global_localization import GlobalLocalizer
from stretch_nav2.localization_scoring import DistanceField, scan_to_points

from test_localization_scoring import (ANGLE_INC, ANGLE_MIN, ORIGIN, RANGE_MAX, RANGE_MIN, RES,
                                       TRUE_POSE, make_grid, raycast)

MAPS = os.path.join(os.path.dirname(__file__), '..', 'maps')


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def base_points(ranges):
    """Scan points in the base frame (laser at the base origin in these tests)."""
    return scan_to_points(ranges, ANGLE_MIN, ANGLE_INC, RANGE_MIN, RANGE_MAX)


def assert_near(cand, pose, xy_tol=0.10, yaw_tol_deg=3.0):
    assert math.hypot(cand.x - pose[0], cand.y - pose[1]) < xy_tol, (cand, pose)
    assert abs(math.degrees(wrap(cand.yaw - pose[2]))) < yaw_tol_deg, (cand, pose)


def generic_raycast(grid, res, origin, pose, n=720, rmax=20.0):
    x, y, yaw = pose
    out = np.full(n, np.inf)
    h, w = grid.shape
    for i in range(n):
        a = yaw - math.pi + i * 2 * math.pi / n
        ca, sa = math.cos(a), math.sin(a)
        r = 0.1
        while r < rmax:
            c = int((x + r * ca - origin[0]) / res)
            ro = int((y + r * sa - origin[1]) / res)
            if not (0 <= ro < h and 0 <= c < w):
                break
            if grid[ro, c] >= 65:
                out[i] = r
                break
            r += res / 4
    return out


@pytest.fixture(scope='module')
def room():
    grid = make_grid()
    return grid, GlobalLocalizer(DistanceField(grid, RES, *ORIGIN))


def test_finds_true_pose(room):
    grid, gl = room
    result = gl.localize(base_points(raycast(grid, TRUE_POSE)))
    assert result.accepted, result.reason
    assert_near(result.best, TRUE_POSE)
    assert result.best.fit > 0.9


@pytest.mark.parametrize('pose', [(1.0, 0.0, -2.0), (6.5, 4.2, 2.5), (3.5, 1.5, 0.0)])
def test_finds_other_poses(room, pose):
    grid, gl = room
    result = gl.localize(base_points(raycast(grid, pose)))
    assert result.accepted, result.reason
    assert_near(result.best, pose)


def test_people_and_noise(room):
    grid, gl = room
    rng = np.random.default_rng(0)
    ranges = raycast(grid, TRUE_POSE) + rng.normal(0.0, 0.03, 720)
    finite = np.flatnonzero(np.isfinite(ranges))
    blocked = rng.choice(finite, size=int(0.2 * finite.size), replace=False)
    ranges[blocked] = np.minimum(ranges[blocked] * 0.5, 0.8)
    result = gl.localize(base_points(ranges))
    assert result.accepted, result.reason
    assert_near(result.best, TRUE_POSE)


def test_symmetric_room_is_ambiguous():
    """An empty rectangle looks the same rotated 180 deg: must not guess."""
    h, w = int(6.0 / RES), int(8.0 / RES)
    grid = np.zeros((h, w), dtype=np.int16)
    grid[:2, :] = grid[-2:, :] = grid[:, :2] = grid[:, -2:] = 100
    pose = (2.5, 2.0, 0.4)
    gl = GlobalLocalizer(DistanceField(grid, RES, 0.0, 0.0))
    result = gl.localize(base_points(generic_raycast(grid, RES, (0.0, 0.0), pose)))
    assert not result.accepted
    assert 'ambiguous' in result.reason
    # Both the true pose and its 180 deg twin are among the candidates.
    twin = (8.0 - pose[0], 6.0 - pose[1], wrap(pose[2] + math.pi))
    assert any(math.hypot(c.x - p[0], c.y - p[1]) < 0.15 for c in result.candidates
               for p in (pose,))
    assert any(math.hypot(c.x - twin[0], c.y - twin[1]) < 0.15 for c in result.candidates)


def test_rotated_map_origin(room):
    """Same room with the map origin rotated: the answer comes back in the map frame."""
    grid, _ = room
    oyaw = math.radians(30)
    ox, oy = 2.0, -1.0
    gl = GlobalLocalizer(DistanceField(grid, RES, ox, oy, origin_yaw=oyaw))
    # The room pose in grid frame, expressed in the rotated map frame.
    gx, gy = TRUE_POSE[0] - ORIGIN[0], TRUE_POSE[1] - ORIGIN[1]
    c, s = math.cos(oyaw), math.sin(oyaw)
    expected = (ox + c * gx - s * gy, oy + s * gx + c * gy, wrap(TRUE_POSE[2] + oyaw))
    result = gl.localize(base_points(raycast(grid, TRUE_POSE)))
    assert result.accepted, result.reason
    assert_near(result.best, expected)


def test_too_few_beams(room):
    _, gl = room
    result = gl.localize(np.array([[1.0, 0.0]] * 5))
    assert not result.accepted and result.best is None


def test_see_through_penalizes_beams_crossing_walls(room):
    grid, gl = room
    pts = base_points(raycast(grid, TRUE_POSE))
    samples, valid = gl._interior(pts)
    gx, gy = TRUE_POSE[0] - ORIGIN[0], TRUE_POSE[1] - ORIGIN[1]
    _, fit, _, through = gl._evaluate(pts, samples, valid, np.array([gx]), np.array([gy]),
                                      TRUE_POSE[2])
    assert through[0] < 0.05 and fit[0] > 0.9
    # Robot placed just behind the left wall, outside the room: most beams cross a wall.
    _, fit, _, through = gl._evaluate(pts, samples, valid, np.array([0.5]), np.array([gy]),
                                      TRUE_POSE[2])
    assert through[0] > 0.3


@pytest.fixture(scope='module')
def real_map():
    meta = yaml.safe_load(open(os.path.join(MAPS, 'dual_ds3.yaml')))
    img = cv2.imread(os.path.join(MAPS, meta['image']), cv2.IMREAD_GRAYSCALE)
    # Trinary map_server conversion: dark = occupied, light = free, grey = unknown.
    grid = np.flipud(np.where(img <= 50, 100, np.where(img >= 250, 0, -1))).astype(np.int16)
    field = DistanceField(grid, meta['resolution'], *meta['origin'][:2])
    return grid, meta, field, GlobalLocalizer(field)


@pytest.mark.parametrize('seed', range(4))
def test_real_map_with_people_and_noise(real_map, seed):
    grid, meta, field, gl = real_map
    rng = np.random.default_rng(seed)
    free = np.argwhere((grid == 0) & (field.dist_m > 0.5))
    r, c = free[rng.integers(len(free))]
    pose = (meta['origin'][0] + (c + 0.37) * meta['resolution'],
            meta['origin'][1] + (r + 0.61) * meta['resolution'], rng.uniform(-math.pi, math.pi))
    ranges = generic_raycast(grid, meta['resolution'], meta['origin'][:2], pose)
    ranges = ranges + rng.normal(0.0, 0.03, ranges.size)
    finite = np.flatnonzero(np.isfinite(ranges))
    blocked = rng.choice(finite, size=int(0.2 * finite.size), replace=False)
    ranges[blocked] = np.minimum(ranges[blocked] * 0.5, 0.8)
    result = gl.localize(scan_to_points(ranges, -math.pi, 2 * math.pi / 720, 0.1, 30.0))
    assert result.accepted, result.reason
    assert_near(result.best, pose)
    assert result.elapsed_s < 3.0


# --- score_pose: the localization monitor's check --------------------------------------------
# Noise-free scans score ~1.0 at the true pose, so these check separation rather than the
# monitor's thresholds: a wrong pose scores at most about half as much.
MAX_WRONG = 0.55


def test_score_pose_true_pose(room):
    grid, gl = room
    c = gl.score_pose(base_points(raycast(grid, TRUE_POSE)), TRUE_POSE)
    assert c.fit > 0.9 and c.see_through < 0.05
    assert_near(c, TRUE_POSE, xy_tol=0.03, yaw_tol_deg=1.0)


def test_score_pose_absorbs_small_drift(room):
    """A few centimetres / degrees off: scored at the corrected pose."""
    grid, gl = room
    drifted = (TRUE_POSE[0] + 0.06, TRUE_POSE[1] - 0.04, TRUE_POSE[2] + math.radians(1.5))
    c = gl.score_pose(base_points(raycast(grid, TRUE_POSE)), drifted)
    assert c.fit > 0.9
    assert_near(c, TRUE_POSE, xy_tol=0.03, yaw_tol_deg=1.0)


@pytest.mark.parametrize('dx, dy, dyaw_deg', [
    (-0.7071, 0.7071, 0.0),
    # Axis-aligned: beams on walls parallel to the shift slide along them and still hit.
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.5, 0.0, 0.0),
    (0.0, 0.0, 15.0),
])
def test_score_pose_wrong_pose(room, dx, dy, dyaw_deg):
    grid, gl = room
    wrong = (TRUE_POSE[0] + dx, TRUE_POSE[1] + dy, TRUE_POSE[2] + math.radians(dyaw_deg))
    c = gl.score_pose(base_points(raycast(grid, TRUE_POSE)), wrong)
    assert c.fit < MAX_WRONG, c


def test_score_pose_people_in_view(room):
    grid, gl = room
    rng = np.random.default_rng(0)
    ranges = raycast(grid, TRUE_POSE)
    finite = np.flatnonzero(np.isfinite(ranges))
    blocked = rng.choice(finite, size=int(0.2 * finite.size), replace=False)
    # People/carts in open space: short returns well away from any mapped wall.
    ranges[blocked] = np.minimum(ranges[blocked] * 0.5, 0.6)
    c = gl.score_pose(base_points(ranges), TRUE_POSE)
    assert c.fit == pytest.approx(0.8, abs=0.05)


def test_score_pose_real_map(real_map):
    """Real map: poses 0.5 m off or 20 deg rotated score well below the true pose (highest
    along corridors, where a slide changes the scan least)."""
    grid, meta, field, gl = real_map
    rng = np.random.default_rng(7)
    free = np.argwhere((grid == 0) & (field.dist_m > 0.7))
    for _ in range(4):
        r, c = free[rng.integers(len(free))]
        pose = (meta['origin'][0] + (c + 0.5) * meta['resolution'],
                meta['origin'][1] + (r + 0.5) * meta['resolution'], rng.uniform(-math.pi, math.pi))
        pts = scan_to_points(generic_raycast(grid, meta['resolution'], meta['origin'][:2], pose),
                             -math.pi, 2 * math.pi / 720, 0.1, 30.0)
        assert gl.score_pose(pts, pose).fit > 0.9
        for dx, dy, dyaw in [(0.5, 0, 0), (-0.5, 0, 0), (0, 0.5, 0), (0, -0.5, 0),
                             (0, 0, 20), (0, 0, -20)]:
            wrong = (pose[0] + dx, pose[1] + dy, pose[2] + math.radians(dyaw))
            assert gl.score_pose(pts, wrong).fit < MAX_WRONG, (pose, wrong)
