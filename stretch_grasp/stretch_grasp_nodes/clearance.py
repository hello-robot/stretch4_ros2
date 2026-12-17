"""How close the robot is to what the lidars see around it, free of ROS nodes."""

import numpy as np

BASE_RADIUS = 0.25      # m, as in stretch_core's base-only footprint
GRIPPER_RADIUS = 0.1    # m, around the line from the base's center to the fingertips
MIN_POINTS = 4          # fewer returns than this are noise


def clearance_ahead(points, velocity, gripper_tip=None):
    """
    Return the gap in meters to the nearest obstacle that `velocity` brings the robot closer to.

    `points` (N, 2) are obstacles, `velocity` (vx, vy) is the base's, and `gripper_tip` (x, y)
    is how far the arm sticks out, all in the base's frame. Without `gripper_tip`, only the base
    is checked, for when the arm is above the obstacles. Infinite if nothing is in the way.
    """
    speed = np.hypot(*velocity)
    if len(points) == 0 or speed == 0.0:
        return np.inf
    direction = np.asarray(velocity) / speed
    # The base is a circle around the origin, and the arm a capsule from there to the tip.
    shapes = [(np.zeros(2), BASE_RADIUS)]
    if gripper_tip is not None:
        shapes.append((np.asarray(gripper_tip, dtype=float), GRIPPER_RADIUS))
    gap = np.inf
    for tip, radius in shapes:
        length2 = tip @ tip
        along = np.clip(points @ tip / length2, 0.0, 1.0) if length2 > 0 else np.zeros(len(points))
        offset = points - along[:, None] * tip
        distance = np.linalg.norm(offset, axis=1)
        # Returns from inside the shape are from the robot itself. One the robot passes by at
        # an angle of more than about 70 degrees is not in the way.
        ahead = (distance > radius) & (offset @ direction > 0.35 * distance)
        gaps = np.sort(distance[ahead] - radius)
        if len(gaps) >= MIN_POINTS:
            gap = min(gap, float(gaps[MIN_POINTS - 1]))
    return gap
