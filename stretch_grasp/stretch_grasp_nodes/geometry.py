"""Camera rays, depth selection and planar pose math, free of ROS nodes."""

import math

import cv2
import numpy as np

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


def pixel_to_ray(u, v, camera_info):
    """Direction (x, y, 1) in the camera's optical frame of a pixel of its distorted image."""
    k = np.array(camera_info.k, dtype=np.float64).reshape(3, 3)
    d = np.array(camera_info.d, dtype=np.float64)
    pixel = np.array([[[u, v]]], dtype=np.float64)
    if camera_info.distortion_model in FISHEYE_MODELS:
        x, y = cv2.fisheye.undistortPoints(pixel, k, d.reshape(-1)[:4])[0, 0]
    elif camera_info.distortion_model in PINHOLE_MODELS:
        # cv2 tells these apart by the number of coefficients.
        criteria = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-9)
        x, y = cv2.undistortPointsIter(pixel, k, d if d.size else None, None, None, criteria)[0, 0]
    else:
        raise ValueError(f"unsupported distortion model '{camera_info.distortion_model}'")
    # cv2.fisheye answers -1e6 where it does not converge.
    if not (abs(x) < 1e3 and abs(y) < 1e3):
        raise ValueError('the pixel is outside what the camera model covers')
    return np.array([x, y, 1.0])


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


def point_along_ray(points, ray, radii_deg, min_points=4, thickness=0.06, min_range=0.1):
    """
    Where a camera ray first meets a surface of a point cloud, or None.

    `points` (N, 3) and `ray` are in the same camera frame. Takes the returns within a small
    angle of the ray, widening it through `radii_deg` until they show a surface. Comparing
    angles, rather than projecting the cloud to pixels, needs no distortion model for points
    far outside the image, where a fisheye's polynomial is meaningless.

    The sensor that took the cloud is not where the camera is, so it can see a wall right
    through where the camera sees an object. A single return close to the ray and in front of
    the wall therefore wins, if its surroundings show that it is part of a surface.
    """
    direction = ray / np.linalg.norm(ray)
    along = points @ direction
    points, along = points[along > min_range], along[along > min_range]
    off_axis = np.linalg.norm(points - along[:, None] * direction, axis=1)
    angle = np.degrees(np.arctan2(off_axis, along))
    for radius in radii_deg:
        close = along[angle <= radius]
        if len(close) == 0:
            continue
        # Nearest first: the surface each of these returns is on, judged by its neighbors.
        for distance in np.sort(close):
            neighbors = along[(angle <= radii_deg[-1]) & (abs(along - distance) <= thickness / 2)]
            if len(neighbors) >= min_points:
                return direction * float(np.median(neighbors))
    return None


def point_from_depth_image(depth_mm, u, v, ray, radii_px=(2, 5, 10), min_points=4, thickness=15.0):
    """Where a pixel's ray meets the surface in an aligned 16-bit depth image, or None."""
    height, width = depth_mm.shape[:2]
    u, v = int(round(u)), int(round(v))
    for radius in radii_px:
        patch = depth_mm[max(v - radius, 0):min(v + radius + 1, height),
                         max(u - radius, 0):min(u + radius + 1, width)]
        depth = front_surface(patch[patch > 0].astype(np.float64), min_points, thickness)
        if depth is not None:
            return ray * depth / 1000.0  # ray has z = 1, so this is at that depth
    return None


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
