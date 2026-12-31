"""Camera rays, depth selection and planar pose math, free of ROS nodes."""

import math

import cv2
import numpy as np
from scipy.spatial import cKDTree

# Names used by ROS and by stretch4_body's DistortionModels.
FISHEYE_MODELS = ('equidistant', 'equidistant_with_recompute_extrinsics', 'fisheye')
PINHOLE_MODELS = ('plumb_bob', 'rational_polynomial', 'wide_angle', '')


def transform_to_matrix(transform):
    """Turn a geometry_msgs/Transform into a 4x4 matrix."""
    q = transform.rotation
    t = transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), t.x],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), t.y],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), t.z],
        [0.0, 0.0, 0.0, 1.0],
    ])


def transform_points(matrix, points):
    """Apply a 4x4 transform to an (N, 3) array."""
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(matrix):
    return math.atan2(matrix[1, 0], matrix[0, 0])


def compose_2d(a, b):
    """Pose `b`, given in frame `a`, in the frame `a` is given in. Poses are (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap_angle(a[2] + b[2]))


def relative_2d(a, b):
    """Pose `b` as seen from pose `a`, both given in the same frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, wrap_angle(b[2] - a[2]))


def pixels_to_rays(pixels, camera_info):
    """
    Directions (x, y, 1) in the camera's optical frame of (N, 2) pixels of its distorted image.

    NaN for pixels outside what the camera model covers.
    """
    k = np.array(camera_info.k, dtype=np.float64).reshape(3, 3)
    d = np.array(camera_info.d, dtype=np.float64)
    pixels = np.asarray(pixels, dtype=np.float64).reshape(-1, 1, 2)
    if camera_info.distortion_model in FISHEYE_MODELS:
        xy = cv2.fisheye.undistortPoints(pixels, k, d.reshape(-1)[:4])
    elif camera_info.distortion_model in PINHOLE_MODELS:
        # cv2 tells these apart by the number of coefficients.
        criteria = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-9)
        xy = cv2.undistortPointsIter(pixels, k, d if d.size else None, None, None, criteria)
    else:
        raise ValueError(f"unsupported distortion model '{camera_info.distortion_model}'")
    rays = np.column_stack([xy.reshape(-1, 2), np.ones(len(pixels))])
    # cv2.fisheye answers -1e6 where it does not converge. 10 is 84 degrees off the axis.
    rays[~(np.abs(rays) < 10).all(axis=1)] = np.nan
    return rays


def points_to_pixels(points, camera_info):
    """
    Pixels of the camera's distorted image where (N, 3) points in its optical frame appear.

    The opposite of pixels_to_rays. NaN for points behind the camera or outside what its model
    covers; pixels may still be outside the image.
    """
    k = np.array(camera_info.k, dtype=np.float64).reshape(3, 3)
    d = np.array(camera_info.d, dtype=np.float64)
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if camera_info.distortion_model in FISHEYE_MODELS:
        def project(p):
            return cv2.fisheye.projectPoints(p, np.zeros(3), np.zeros(3), k, d.reshape(-1)[:4])[0]
    elif camera_info.distortion_model in PINHOLE_MODELS:
        def project(p):
            return cv2.projectPoints(p, np.zeros(3), np.zeros(3), k, d if d.size else None)[0]
    else:
        raise ValueError(f"unsupported distortion model '{camera_info.distortion_model}'")
    pixels = np.full((len(points), 2), np.nan)
    with np.errstate(divide='ignore', invalid='ignore'):
        xy = points[:, :2] / points[:, 2:]
    # As in pixels_to_rays: 10 is 84 degrees off the axis.
    covered = (points[:, 2] > 0) & (np.abs(xy) < 10).all(axis=1)
    if covered.any():
        pixels[covered] = project(points[covered].reshape(-1, 1, 3)).reshape(-1, 2)
    return pixels


def front_surface(distances, min_points, thickness):
    """
    Distance of the nearest surface in `distances`, or None.

    The surface is the closest `min_points` or more returns that lie within `thickness` of
    each other. Looking for the nearest one, not the median of everything, is what stops the
    wall behind an object from being picked through the gaps around it; requiring several
    returns keeps a single stray one from counting.
    """
    distances = np.sort(np.asarray(distances, dtype=np.float64))
    if len(distances) < min_points:
        return None
    dense = distances[min_points - 1:] - distances[:len(distances) - min_points + 1] <= thickness
    if not dense.any():
        return None
    start = distances[np.argmax(dense)]
    return float(np.median(distances[(distances >= start) & (distances <= start + thickness)]))


def surfaces_along_rays(points, rays, radii_deg, angular_error_deg=0.5, min_points=4,
                        thickness=0.06, min_range=0.1, max_returns=128):
    """
    How far along each camera ray the first surface of a point cloud is, and how sure that is.

    `points` (N, 3) and `rays` (M, 3) are in the same camera frame. Takes the returns within a
    small angle of a ray, widening it through `radii_deg` until they show a surface. Comparing
    angles, rather than projecting the cloud to pixels, needs no distortion model for points
    far outside the image, where a fisheye's polynomial is meaningless.

    The sensor that took the cloud is not where the camera is, so it can see a wall right
    through where the camera sees an object. A single return close to the ray and in front of
    the wall therefore wins, if its surroundings show that it is part of a surface.

    Returns (distances, errors) in meters, with NaN where there is no surface. The error covers
    `angular_error_deg` between the camera and the cloud, how far from the ray the surface was
    actually seen, and whether another surface is closer to the ray, as just past the edge of
    an object.
    """
    distances, errors = np.full(len(rays), np.nan), np.full(len(rays), np.nan)
    ranges = np.linalg.norm(points, axis=1)
    points, ranges = points[ranges > min_range], ranges[ranges > min_range]
    valid = np.flatnonzero(np.isfinite(rays).all(axis=1))
    if len(points) == 0 or len(valid) == 0:
        return distances, errors
    directions = rays[valid] / np.linalg.norm(rays[valid], axis=1, keepdims=True)
    tree = cKDTree(points / ranges[:, None], balanced_tree=False, compact_nodes=False)
    # Unit vectors at an angle a are 2 sin(a / 2) apart. Nearest first; misses are infinite.
    chords, indices = tree.query(directions, k=max_returns,
                                 distance_upper_bound=2 * math.sin(math.radians(radii_deg[-1]) / 2))
    angles = 2 * np.arcsin(np.minimum(chords / 2, 1.0))
    angles[np.isinf(chords)] = np.inf
    along = np.append(ranges, np.nan)[indices] * np.cos(np.where(np.isinf(angles), 0.0, angles))

    for block in np.array_split(np.arange(len(valid)), len(valid) // 1000 + 1):
        a, r = angles[block], along[block]
        with np.errstate(invalid='ignore'):
            on_surface = (np.abs(r[:, :, None] - r[:, None, :]) <= thickness / 2).sum(axis=2) >= min_points
        nearest = np.full(len(block), np.inf)
        for radius in radii_deg:
            close = np.where(on_surface & (a <= math.radians(radius)), r, np.inf).min(axis=1)
            nearest = np.where(np.isinf(nearest), close, nearest)
        found = np.isfinite(nearest)
        block, a, r, nearest = block[found], a[found], r[found], nearest[found]
        if len(block) == 0:
            continue
        with np.errstate(invalid='ignore'):
            surface = np.abs(r - nearest[:, None]) <= thickness / 2
        distance = np.nanmedian(np.where(surface, r, np.nan), axis=1)
        off_axis = np.where(surface, a, np.inf).min(axis=1)
        # A surface that was only seen to the side of the ray may not be what is at the ray.
        beside = off_axis > math.radians(angular_error_deg)
        other = np.where(beside, np.abs(np.nanmedian(r[:, :3], axis=1) - distance), 0.0)
        spread = np.nanstd(np.where(surface, r, np.nan), axis=1)
        distances[valid[block]] = distance
        errors[valid[block]] = np.hypot(
            distance * np.sin(off_axis + math.radians(angular_error_deg)), np.maximum(other, spread))
    return distances, errors


def point_from_depth_image(depth_mm, u, v, ray, radii_px=(2, 5, 10), min_points=4, thickness=15.0):
    """
    Where a pixel's ray meets the surface in an aligned 16-bit depth image, and the error.

    Returns (point, error in meters), or (None, None).
    """
    height, width = depth_mm.shape[:2]
    u, v = int(round(u)), int(round(v))
    for radius in radii_px:
        patch = depth_mm[max(v - radius, 0):min(v + radius + 1, height),
                         max(u - radius, 0):min(u + radius + 1, width)]
        depth = front_surface(patch[patch > 0].astype(np.float64), min_points, thickness)
        if depth is not None:
            # Stereo is off by a few percent. At an edge, the pixel itself may be on something else.
            own = depth_mm[min(max(v, 0), height - 1), min(max(u, 0), width - 1)]
            error = 0.03 * depth + (abs(float(own) - depth) if own else 0.0)
            return ray * depth / 1000.0, error / 1000.0  # ray has z = 1, so this is at that depth
    return None, None


def unrotate_pixel(u, v, width, height, quarter_turns):
    """
    Map a pixel of np.rot90(image, quarter_turns) back to `image`.

    `width` and `height` are those of the unrotated image.
    """
    for k in range(quarter_turns % 4, 0, -1):
        # The image this turn was applied to: its size swaps with every turn before it.
        w = width if k % 2 == 1 else height
        u, v = w - 1 - v, u
    return u, v


def rotate_pixel(u, v, width, height, quarter_turns):
    """
    Map a pixel of `image` to np.rot90(image, quarter_turns): the opposite of unrotate_pixel.

    `width` and `height` are those of the unrotated image.
    """
    for _ in range(quarter_turns % 4):
        u, v, width, height = v, width - 1 - u, height, width
    return u, v
