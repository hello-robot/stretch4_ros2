"""Choose a base pose and arm configuration that puts the gripper in front of an object."""

import contextlib
from dataclasses import dataclass
import io
import math

import numpy as np
import pinocchio as pin

from stretch4_kinematics import StretchJointPositions, StretchKinematics

from stretch_grasp_nodes.geometry import compose_2d, relative_2d, wrap_angle

GRASP_FRAME = 'grasp_center_link'
JOINTS = ('lift', 'arm', 'wrist_yaw', 'wrist_pitch', 'wrist_roll')


class PlanningError(Exception):
    """There is no pre-grasp pose for the target; the message says why."""


@dataclass
class PregraspPlan:
    """A pre-grasp pose. Everything is in the base_footprint frame it was planned from."""

    base: tuple         # (x, y, yaw) to move the base to
    heading: float      # yaw the gripper approaches along
    pitch: float        # wrist pitch, positive is down
    joints: dict        # joint name (without '_joint') -> position once the base is there
    drives: bool        # whether the base has to translate, not just turn


class PregraspPlanner:
    """
    Plan pre-grasp poses with stretch4_kinematics.

    Distances are in meters and angles in radians. pregrasp_server sets all of these from its
    parameters (see config/pregrasp.yaml) except min_height and min_target_distance, which keep
    their defaults.

    standoff: how far short of the target the grasp center stops, along the direction the
        gripper points in.
    nominal_arm: the arm extension to aim for when the base drives up. About half of the
        arm's travel, to leave it room to extend and close in on the object afterwards.
    arm_tolerance: how far beyond nominal_arm the arm may reach to save driving. If the target
        is within nominal_arm + arm_tolerance by only turning, the base only turns.
    pitches: wrist pitches to try, in order of preference; positive is down. The first that
        reaches the target is used.
    min_height: the lowest the grasp center may be above the floor. Pitches that would put it
        lower are skipped, as a steep downward pitch would for an object on the floor.
    min_target_distance: targets closer than this to the center of the base, horizontally, are
        refused. They are usually a click on the robot itself.
    use_calibrated_urdf: plan with the robot's calibrated URDF rather than the nominal one.
    """

    def __init__(self, standoff=0.05, nominal_arm=0.275, arm_tolerance=0.05,
                 pitches=(0.35, 0.0, 0.8, 1.2), min_height=0.05, min_target_distance=0.3,
                 use_calibrated_urdf=True):
        self.standoff = standoff
        self.nominal_arm = nominal_arm
        self.arm_tolerance = arm_tolerance
        self.pitches = tuple(pitches)
        self.min_height = min_height
        self.min_target_distance = min_target_distance
        self.kinematics = StretchKinematics(use_calibrated_urdf=use_calibrated_urdf)

    def pregrasp_pose(self, target, heading, pitch):
        """Pose of the grasp center: `standoff` short of the target, pointing at it."""
        rotation = pin.rpy.rpyToMatrix(0.0, pitch, heading)
        return pin.SE3(rotation, np.asarray(target, dtype=float) - self.standoff * rotation[:, 0])

    def solve_arm(self, target, heading, pitch):
        """
        Solve IK without moving the base other than turning it.

        Returns (turn, joints), or None if the pose is out of reach.
        """
        # Solve with the approach along x and turn the answer back: the solver starts from a
        # turn of zero, so this keeps it near the solution wherever the target is.
        c, s = math.cos(-heading), math.sin(-heading)
        x, y, z = target
        pose = self.pregrasp_pose((c * x - s * y, s * x + c * y, z), 0.0, pitch)
        try:
            # The solver prints a warning for every pose it cannot reach, which is routine here.
            with contextlib.redirect_stdout(io.StringIO()):
                q = self.kinematics.inverse_6dof_local(GRASP_FRAME, target_pose=pose)
        except (ValueError, np.linalg.LinAlgError):
            return None
        return wrap_angle(q.base_theta + heading), {name: float(getattr(q, name)) for name in JOINTS}

    def plan_in_place(self, target, heading, pitches):
        """Plan a pose that needs no driving, trying `pitches` in order, or return None."""
        for pitch in pitches:
            solution = self.solve_arm(target, heading, pitch)
            if solution is not None:
                turn, joints = solution
                return PregraspPlan((0.0, 0.0, turn), heading, pitch, joints, drives=False)
        return None

    def plan(self, target):
        """Plan for `target`, a point in the current base_footprint frame."""
        target = np.asarray(target, dtype=float)
        if not np.isfinite(target).all():
            raise PlanningError('The target is not a valid point')
        if math.hypot(target[0], target[1]) < self.min_target_distance:
            raise PlanningError('The target is on or right next to the robot itself')

        # Approach from where the robot is: that side of the object is the one it can see.
        heading = math.atan2(target[1], target[0])
        pitches = [p for p in self.pitches
                   if self.pregrasp_pose(target, heading, p).translation[2] >= self.min_height]

        in_place = self.plan_in_place(target, heading, pitches)
        # Drive up rather than reach far, to leave the arm room to close in on the object.
        if in_place is not None and in_place.joints['arm'] <= self.nominal_arm + self.arm_tolerance:
            return in_place

        for pitch in pitches:
            reach = self.kinematics.forward(
                StretchJointPositions(arm=self.nominal_arm, wrist_pitch=pitch), GRASP_FRAME)
            gripper = self.pregrasp_pose(target, heading, pitch).translation
            base = compose_2d((float(gripper[0]), float(gripper[1]), heading),
                              (-float(reach.translation[0]), -float(reach.translation[1]), 0.0))
            solution = self.solve_arm(self.from_base(target, base), 0.0, pitch)
            if solution is not None:
                turn, joints = solution
                return PregraspPlan(compose_2d(base, (0.0, 0.0, turn)), heading, pitch, joints, drives=True)

        if in_place is not None:
            return in_place
        raise PlanningError(f'The gripper cannot reach an object at a height of {target[2]:.2f} m')

    @staticmethod
    def from_base(target, base):
        """Express `target` in the frame of a base at (x, y, yaw)."""
        x, y, _ = relative_2d(base, (target[0], target[1], 0.0))
        return np.array([x, y, target[2]])
