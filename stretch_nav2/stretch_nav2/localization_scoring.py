"""Helpers shared by the localization monitor and global localization: the map's
distance field, scan and TF conversions, and AMCL covariance.
"""
import math

import cv2
import numpy as np


class DistanceField:
    """Metric distance (m) from every map cell to the nearest occupied cell."""

    def __init__(self, grid, resolution, origin_x, origin_y, origin_yaw=0.0, occupied_thresh=65):
        """Build from an OccupancyGrid's data.

        grid: (height, width) array of OccupancyGrid values (-1 unknown, 0..100 occupancy),
              row 0 at the map origin, as nav_msgs/OccupancyGrid lays it out.
        """
        grid = np.asarray(grid)
        if grid.ndim != 2:
            raise ValueError(f'grid must be 2D, got shape {grid.shape}')
        self.height, self.width = grid.shape
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.origin_yaw = float(origin_yaw)
        self.grid = grid  # raw occupancy, kept for global localization's free-space search
        self.num_occupied = int(np.count_nonzero(grid >= occupied_thresh))

        # distanceTransform measures the distance to the nearest zero pixel, so obstacles are 0
        # and free/unknown cells are 1.
        mask = np.where(grid >= occupied_thresh, 0, 1).astype(np.uint8)
        self.dist_m = (cv2.distanceTransform(mask, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
                       * self.resolution)

    @classmethod
    def from_occupancy_grid(cls, msg, occupied_thresh=65):
        info = msg.info
        q = info.origin.orientation
        grid = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        return cls(grid, info.resolution, info.origin.position.x, info.origin.position.y,
                   yaw_from_quaternion(q.x, q.y, q.z, q.w), occupied_thresh)


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def rotation_matrix_from_quaternion(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max):
    """Valid LaserScan beams as (N, 2) points in the laser frame."""
    ranges = np.asarray(ranges, dtype=np.float64)
    angles = angle_min + angle_increment * np.arange(ranges.size)
    valid = np.isfinite(ranges) & (ranges > range_min) & (ranges < range_max)
    r, a = ranges[valid], angles[valid]
    return np.column_stack((r * np.cos(a), r * np.sin(a)))


def transform_points(points_xy, translation, quaternion):
    """Apply a full 3D transform (laser in the z=0 plane of its frame) and keep x, y. """
    pts = np.asarray(points_xy, dtype=np.float64).reshape(-1, 2)
    rot = rotation_matrix_from_quaternion(*quaternion)
    out = pts @ rot[:2, :2].T  # z = 0, so only the first two columns contribute
    return out + np.asarray(translation[:2], dtype=np.float64)


def level_points(points_xy, quaternion):
    """Laser points (N, 2) in the map plane, relative to the laser's position and heading.

    Rotates by the laser's full 3D rotation (so a tilted mount stays correct), then undoes its
    heading. Returns (points, heading): with the laser's map x, y that is a pose and a scan for
    GlobalLocalizer.score_pose.
    """
    yaw = yaw_from_quaternion(*quaternion)
    pts = transform_points(points_xy, (0.0, 0.0, 0.0), quaternion)
    c, s = math.cos(yaw), math.sin(yaw)
    return pts @ np.array([[c, s], [-s, c]]).T, yaw


def pose_sigmas(covariance):
    """(sigma_xy, sigma_yaw) from a row-major 6x6 pose covariance; sigma_xy combines x and y."""
    return (math.sqrt(max(0.0, covariance[0] + covariance[7])),
            math.sqrt(max(0.0, covariance[35])))
