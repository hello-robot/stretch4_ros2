"""Find the robot's pose on the map from one scan.

A pose's fit is the fraction of beams that end within `inlier_dist_m` of an obstacle without
passing through a wall on the way. `localize` searches the whole map coarse to fine and accepts
the best pose only if its fit reaches `accept_score` and beats the best distinct alternative by
`ambiguity_margin`. `score_pose` scores a known pose (the localization check).
"""
import math
import time
from dataclasses import dataclass, field as dc_field

import cv2
import numpy as np

from stretch_nav2.localization_scoring import DistanceField


# Distance (m) assigned to beam endpoints outside the map; also the scale of the smooth objective.
MAX_ERROR_M = 0.50

# Beams used in refinement stages 2 and 3; the coarse pass uses
# coarse_num_beams.
REFINE_BEAMS = 120
FINAL_BEAMS = 360

# Stage-2 results that go on to stage 3.
NUM_FINAL = 5

# Refinement grids. Stage 2 searches +-1 coarse step around each candidate; stage 3 searches
# +-1 stage-2 step around each stage-2 result.
REFINE_XY_STEP_M = 0.10
REFINE_YAW_STEP_DEG = 2.0
FINAL_XY_STEP_M = 0.025
FINAL_YAW_STEP_DEG = 0.5

# Stage-2 results this close are the same local optimum: refine only one of them.
SAME_BASIN_M = 0.10
SAME_BASIN_DEG = 3.0
# Coarse candidates kept for refinement are at least this many coarse steps apart (or rotated).
COARSE_SPACING = 1.5
# The coarse pass keeps at most this many top scores to pick spaced candidates from.
COARSE_SHORTLIST = 2000

# A coarse candidate is up to half a step off in position and heading. A beam endpoint then lands
# up to (half the cell diagonal + range * sin(half the heading step)) from where it should; this
# range is the beam length the coarse hit tolerance is sized for.
COARSE_TOLERANCE_RANGE_M = 1.5

# See-through check: points sampled along each beam (up to ray_end_margin_m short of its end).
RAY_SAMPLES = 8
# Coarse pass memory bound: lookups per chunk of candidate positions.
COARSE_CHUNK_LOOKUPS = 3_000_000


@dataclass
class LocalizerParams:
    """Settings worth tuning per site; the node exposes each field as a ROS parameter."""

    # Candidate positions are at least this far from any obstacle.
    min_clearance_m: float = 0.15
    # Coarse search grid. Smaller steps are slower but find poses in tighter spots.
    search_xy_step_m: float = 0.25
    search_yaw_step_deg: float = 10.0
    # A beam endpoint this close to a mapped obstacle is a hit. Tight on purpose: in clutter,
    # wrong poses also get most endpoints within 0.2 m of something.
    inlier_dist_m: float = 0.10
    # Minimum fit to accept the best pose.
    accept_score: float = 0.40
    # The best pose must beat the best distinct alternative by this much ...
    ambiguity_margin: float = 0.10
    # ... where distinct means at least this far away or this much rotated.
    distinct_dist_m: float = 1.0
    distinct_yaw_deg: float = 30.0
    # A beam sample this close to a wall is in it. Under half a cell means "in a wall cell"; a
    # wider band also flags beams that run along a wall at the true pose.
    wall_band_m: float = 0.025
    # Obstacle blobs smaller than this are not walls (specks a planar beam passes between).
    # Larger values also drop the furniture that tells similar places apart.
    min_wall_blob_cells: int = 10
    # Map values below this are free space (the map .yaml's free_thresh of 0.25).
    free_thresh: int = 25
    # Beams scored per candidate in the coarse pass. Fewer is faster but less discriminating.
    coarse_num_beams: int = 90
    # Coarse candidates refined. More is slower but less likely to miss the true pose in large or
    # repetitive maps.
    num_refine: int = 30
    # The see-through check stops this short of each beam's endpoint, so the wall the beam hit
    # doesn't count against it.
    ray_end_margin_m: float = 0.30


@dataclass
class Candidate:
    x: float               # map frame, metres
    y: float
    yaw: float             # map frame, radians in [-pi, pi)
    fit: float             # fraction of beams that hit an obstacle and don't pass through a wall
    inlier_ratio: float    # fraction of beam endpoints near an obstacle
    see_through: float     # fraction of beams that pass through a wall
    soft_score: float = 0.0

    def __str__(self):
        return (f'(x={self.x:.2f}, y={self.y:.2f}, yaw={math.degrees(self.yaw):.0f} deg, '
                f'fit={self.fit:.2f})')


@dataclass
class GlobalResult:
    accepted: bool
    reason: str
    best: Candidate = None
    runner_up: Candidate = None                           # best candidate distinct from `best`
    candidates: list = dc_field(default_factory=list)     # fully refined, best first
    num_coarse_poses: int = 0
    elapsed_s: float = 0.0


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _rot(points, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, -s], [s, c]]).T


def _subset(points, n):
    """At most n points spread evenly over the scan."""
    idx = np.linspace(0, points.shape[0] - 1, min(points.shape[0], n)).round().astype(int)
    return points[idx]


class GlobalLocalizer:
    def __init__(self, field: DistanceField, params: LocalizerParams = None):
        self.f = field
        self.p = params or LocalizerParams()
        self.res = field.resolution
        self.yaw_step = math.radians(self.p.search_yaw_step_deg)
        self.distinct_yaw = math.radians(self.p.distinct_yaw_deg)
        self.ray_fracs = np.arange(1, RAY_SAMPLES + 1) / (RAY_SAMPLES + 1)

        # Candidate positions: known-free cells with room for the robot, on the coarse grid.
        self.step_cells = max(1, int(round(self.p.search_xy_step_m / self.res)))
        self.xy_step_m = self.step_cells * self.res
        grid = field.grid
        free = ((grid >= 0) & (grid < self.p.free_thresh)
                & (field.dist_m >= self.p.min_clearance_m))
        on_grid = np.zeros_like(free)
        on_grid[::self.step_cells, ::self.step_cells] = True
        self.cand_rows, self.cand_cols = np.nonzero(free & on_grid)

        # Walls for the see-through check exclude small specks; endpoint hits use every obstacle.
        self._wall_dist = self._solid_wall_distance()

        self.coarse_inlier_dist_m = (self.p.inlier_dist_m
                                     + self.xy_step_m * math.sqrt(2) / 2
                                     + COARSE_TOLERANCE_RANGE_M * math.sin(self.yaw_step / 2))
        self._coarse_inlier = field.dist_m <= self.coarse_inlier_dist_m
        self._wall = self._wall_dist <= self.p.wall_band_m
        self._pad = None  # padded lookup tables, sized lazily to the scan's max range

    def _solid_wall_distance(self):
        occupied = (self.f.dist_m == 0).astype(np.uint8)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(occupied, connectivity=8)
        keep = np.zeros(n, dtype=bool)
        keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= self.p.min_wall_blob_cells
        walls = keep[labels]
        self.num_wall_cells = int(walls.sum())
        mask = np.where(walls, 0, 1).astype(np.uint8)
        return cv2.distanceTransform(mask, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * self.res

    @property
    def num_positions(self):
        return self.cand_rows.size

    def _to_map(self, gx, gy, gyaw):
        """Grid-frame pose (metres from origin, grid-aligned) -> map-frame pose."""
        c, s = math.cos(self.f.origin_yaw), math.sin(self.f.origin_yaw)
        return (self.f.origin_x + c * gx - s * gy,
                self.f.origin_y + s * gx + c * gy,
                _wrap(gyaw + self.f.origin_yaw))

    def _to_grid(self, x, y, yaw):
        """Map-frame pose -> grid-frame pose (inverse of _to_map)."""
        dx, dy = x - self.f.origin_x, y - self.f.origin_y
        c, s = math.cos(self.f.origin_yaw), math.sin(self.f.origin_yaw)
        return c * dx + s * dy, -s * dx + c * dy, _wrap(yaw - self.f.origin_yaw)

    def _interior(self, pts):
        """Samples along each beam, short of its endpoint: (M, K, 2) and valid mask (M, K)."""
        r = np.hypot(pts[:, 0], pts[:, 1])
        samples = pts[:, None, :] * self.ray_fracs[None, :, None]
        valid = (r[:, None] * self.ray_fracs[None, :]) < (r[:, None] - self.p.ray_end_margin_m)
        return samples, valid

    # ---------------------------------------------------------------- coarse
    def _padded(self, max_range_m):
        pad = int(math.ceil(max_range_m / self.res)) + 2
        if self._pad is None or self._pad[0] < pad:
            inlier = np.pad(self._coarse_inlier, pad, constant_values=False)
            wall = np.pad(self._wall, pad, constant_values=False)
            self._pad = (pad, inlier.shape[1], inlier.ravel(), wall.ravel())
        return self._pad

    def _cell_offsets(self, pts_rot, width):
        """Flat cell offsets for points relative to a candidate at a cell centre."""
        q = pts_rot / self.res
        return (np.floor(0.5 + q[..., 1]).astype(np.int64) * width
                + np.floor(0.5 + q[..., 0]).astype(np.int64))

    def _coarse(self, points):
        """Fit for every (yaw, position) candidate -> yaws, (num_yaws, num_positions)."""
        pts = _subset(points, self.p.coarse_num_beams)
        m = pts.shape[0]
        samples, valid = self._interior(pts)
        pad, width, inlier_flat, wall_flat = self._padded(float(np.max(np.hypot(*pts.T))))
        base = (self.cand_rows + pad) * width + (self.cand_cols + pad)
        yaws = np.arange(0.0, 2 * math.pi, self.yaw_step)
        scores = np.empty((yaws.size, base.size), dtype=np.float32)
        k = samples.shape[1]
        chunk = max(1, COARSE_CHUNK_LOOKUPS // (m * (k + 1)))
        for i, yaw in enumerate(yaws):
            end_off = self._cell_offsets(_rot(pts, yaw), width)                     # (M,)
            smp_off = self._cell_offsets(
                _rot(samples.reshape(-1, 2), yaw).reshape(m, k, 2), width)           # (M, K)
            for j in range(0, base.size, chunk):
                b = base[j:j + chunk, None]
                hit = inlier_flat[b + end_off[None, :]]                              # (P, M)
                through = (wall_flat[b[:, :, None] + smp_off[None, :, :]] & valid).any(axis=-1)
                scores[i, j:j + chunk] = (hit & ~through).sum(axis=1)
        return yaws, scores / m

    def _pick_spaced(self, yaws, scores, k):
        """Top-k coarse candidates, each COARSE_SPACING steps from the others (position or yaw)."""
        flat = scores.ravel()
        top = min(flat.size, max(COARSE_SHORTLIST, 50 * k))
        order = np.argpartition(-flat, top - 1)[:top]
        order = order[np.argsort(-flat[order])]
        picked = []
        min_d = COARSE_SPACING * self.xy_step_m
        min_yaw = COARSE_SPACING * self.yaw_step
        for o in order:
            yi, pi = divmod(int(o), scores.shape[1])
            gx = (self.cand_cols[pi] + 0.5) * self.res
            gy = (self.cand_rows[pi] + 0.5) * self.res
            yaw = yaws[yi]
            if all(math.hypot(gx - px, gy - py) >= min_d or abs(_wrap(yaw - pyaw)) >= min_yaw
                   for px, py, pyaw in picked):
                picked.append((gx, gy, yaw))
                if len(picked) >= k:
                    break
        return picked

    # ---------------------------------------------------------------- fine
    def _lookup(self, gx, gy, table):
        """Table value at grid-frame points (any shape); outside the map = MAX_ERROR_M."""
        h, w = table.shape
        cx = np.floor(gx / self.res).astype(np.int64)
        cy = np.floor(gy / self.res).astype(np.int64)
        inside = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
        d = np.full(gx.shape, MAX_ERROR_M)
        d[inside] = table[cy[inside], cx[inside]]
        return d

    def _evaluate(self, pts, samples, valid, xs, ys, yaw):
        """Per-pose (soft, fit, inlier_ratio, see_through) for positions xs, ys at one yaw."""
        rot = _rot(pts, yaw)
        d_end = self._lookup(xs[:, None] + rot[None, :, 0], ys[:, None] + rot[None, :, 1],
                             self.f.dist_m)
        m, k = valid.shape
        srot = _rot(samples.reshape(-1, 2), yaw).reshape(m, k, 2)
        sx = xs[:, None, None] + srot[None, :, :, 0]
        sy = ys[:, None, None] + srot[None, :, :, 1]
        in_wall = self._lookup(sx, sy, self._wall_dist) <= self.p.wall_band_m
        through = (in_wall & valid).any(axis=-1)                                     # (P, M)
        hit = d_end <= self.p.inlier_dist_m
        # Smooth objective that peaks at exact alignment (the hit count has flat plateaus).
        soft = (np.clip(1.0 - d_end / MAX_ERROR_M, 0.0, 1.0) * ~through).mean(axis=1)
        return soft, (hit & ~through).mean(axis=1), hit.mean(axis=1), through.mean(axis=1)

    def _local_search(self, beams, pose, xy_half, xy_step, yaw_half, yaw_step):
        """Best pose by soft score on a grid around `pose`: (gx, gy, yaw, soft, fit, inl, thr)."""
        pts, samples, valid = beams
        gx, gy, yaw = pose[:3]
        offs = np.arange(-xy_half, xy_half + 1e-9, xy_step)
        dx, dy = (a.ravel() for a in np.meshgrid(offs, offs))
        best = None
        for dyaw in np.arange(-yaw_half, yaw_half + 1e-9, yaw_step):
            soft, fit, inl, thr = self._evaluate(pts, samples, valid, gx + dx, gy + dy, yaw + dyaw)
            i = int(np.argmax(soft))
            if best is None or soft[i] > best[3]:
                best = (gx + dx[i], gy + dy[i], yaw + dyaw,
                        float(soft[i]), float(fit[i]), float(inl[i]), float(thr[i]))
        return best

    def _is_distinct(self, a, b):
        return (math.hypot(a[0] - b[0], a[1] - b[1]) >= self.p.distinct_dist_m
                or abs(_wrap(a[2] - b[2])) >= self.distinct_yaw)

    # ---------------------------------------------------------------- public
    def score_pose(self, points, pose):
        """Best Candidate within REFINE_XY_STEP_M / REFINE_YAW_STEP_DEG of `pose`.

        points: (N, 2) scan points in the frame `pose` is the pose of.
        pose:   (x, y, yaw) in the map frame.
        The small search keeps a few centimetres of drift from counting against the pose.
        """
        pts = _subset(np.asarray(points, dtype=np.float64).reshape(-1, 2), FINAL_BEAMS)
        beams = (pts, *self._interior(pts))
        gx, gy, gyaw, soft, fit, inl, thr = self._local_search(
            beams, self._to_grid(*pose), REFINE_XY_STEP_M, FINAL_XY_STEP_M,
            math.radians(REFINE_YAW_STEP_DEG), math.radians(FINAL_YAW_STEP_DEG))
        return Candidate(*self._to_map(gx, gy, gyaw), fit=fit, inlier_ratio=inl,
                         see_through=thr, soft_score=soft)

    def localize(self, points_base, min_beams=20):
        """Find the base pose in the map from scan points in the robot base frame (N x 2)."""
        t0 = time.perf_counter()
        pts = np.asarray(points_base, dtype=np.float64).reshape(-1, 2)
        if pts.shape[0] < min_beams:
            return GlobalResult(False, f'only {pts.shape[0]} valid beams (< {min_beams})')
        if self.num_positions == 0:
            return GlobalResult(False, 'map has no free cells to search')

        yaws, scores = self._coarse(pts)
        coarse = self._pick_spaced(yaws, scores, self.p.num_refine)

        # Stage 2 only has to land in the right basin: a beam subset is enough.
        mid = _subset(pts, REFINE_BEAMS)
        mid_beams = (mid, *self._interior(mid))
        refined = sorted((self._local_search(mid_beams, c, self.xy_step_m, REFINE_XY_STEP_M,
                                             self.yaw_step, math.radians(REFINE_YAW_STEP_DEG))
                          for c in coarse), key=lambda r: -r[3])
        basins = []
        for r in refined:
            if all(math.hypot(r[0] - b[0], r[1] - b[1]) > SAME_BASIN_M
                   or abs(_wrap(r[2] - b[2])) > math.radians(SAME_BASIN_DEG) for b in basins):
                basins.append(r)

        # Stage 3 on the best basins and on the best ones distinct from the leader.
        leader = basins[0]
        distinct = [b for b in basins if self._is_distinct(b, leader)]
        to_finish = basins[:NUM_FINAL] + [b for b in distinct[:NUM_FINAL]
                                          if b not in basins[:NUM_FINAL]]
        fine = _subset(pts, FINAL_BEAMS)
        fine_beams = (fine, *self._interior(fine))
        final = [self._local_search(fine_beams, b, REFINE_XY_STEP_M, FINAL_XY_STEP_M,
                                    math.radians(REFINE_YAW_STEP_DEG),
                                    math.radians(FINAL_YAW_STEP_DEG))
                 for b in to_finish]
        final.sort(key=lambda r: (-r[4], -r[3]))

        cands = [Candidate(*self._to_map(gx, gy, gyaw), fit=fit, inlier_ratio=inl,
                           see_through=thr, soft_score=soft)
                 for gx, gy, gyaw, soft, fit, inl, thr in final]
        best = cands[0]
        runner = next((c for r, c in zip(final[1:], cands[1:])
                       if self._is_distinct(r, final[0])), None)

        result = GlobalResult(False, '', best, runner, cands, num_coarse_poses=int(scores.size))
        if best.fit < self.p.accept_score:
            result.reason = f'best fit too weak: {best} < accept_score {self.p.accept_score:.2f}'
        elif runner is not None and best.fit - runner.fit < self.p.ambiguity_margin:
            result.reason = (f'ambiguous: {best} vs {runner} differ by less than '
                             f'{self.p.ambiguity_margin:.2f}')
        else:
            result.accepted = True
            result.reason = 'ok'
        result.elapsed_s = time.perf_counter() - t0
        return result
