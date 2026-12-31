#!/usr/bin/env python3
"""
Action server that moves the robot to a pre-grasp pose in front of a point.

If the object is within about half the arm's reach, the base only turns. Otherwise the base
drives to a staging pose a little short of the final one, raises the arm there, then goes
straight in, so the gripper does not rise up into the edge of a table. The drive to the
staging pose is Nav2's with `use_nav2`, and a straight line otherwise.

With obstacle avoidance, the base stops `min_clearance` short of anything in the way, and the
arm makes up for the rest if it can. The collision monitor alone is not enough for that: it
slows the base down as it gets closer, so a base on its way to a point past the edge of a table
creeps up until it touches. It may also not know about the gripper.
"""

import math
import threading
import time
import traceback

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
import numpy as np
import pinocchio as pin
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool
import tf2_ros
from trajectory_msgs.msg import JointTrajectoryPoint

from stretch_grasp.action import MoveToPregrasp
from stretch4_kinematics import StretchJointPositions
from stretch_grasp_nodes.clearance import clearance_ahead
from stretch_grasp_nodes.geometry import (
    compose_2d,
    relative_2d,
    transform_points,
    transform_to_matrix,
    yaw_of,
)
from stretch_grasp_nodes.planner import GRASP_FRAME, PlanningError, PregraspPlanner

BASE_FRAME = 'base_footprint'
CONTROL_PERIOD = 0.05   # s; the driver stops the base after 0.5 s without a command
STALE_AFTER = 1.0       # s
SCAN_STALE_AFTER = 1.5  # s; scans can take most of a second to arrive
GRIPPER_OVERHANG = 0.35  # m, about how far the retracted arm sticks out past the base; extending adds to it
# The goal field and parameter that limits each joint's speed.
JOINT_SPEEDS = {'lift': 'linear_speed', 'arm': 'linear_speed',
                'wrist_yaw': 'wrist_speed', 'wrist_pitch': 'wrist_speed', 'wrist_roll': 'wrist_speed'}
POSITION_TOLERANCE = 0.02  # m
ANGLE_TOLERANCE = 0.015    # rad


class PregraspFailed(Exception):
    """The motion cannot go on; the message says why."""


class PregraspCanceled(Exception):
    """The client canceled the goal."""


class Blocked(PregraspFailed):
    """The base stopped making progress."""


class PregraspServer(Node):
    """Serve ~/move_to_pregrasp."""

    def __init__(self, **kwargs):
        super().__init__('stretch_grasp', **kwargs)
        self.declare_parameter('use_nav2', False)
        self.declare_parameter('use_obstacle_avoidance', True)
        self.declare_parameter('use_calibrated_urdf', True)
        self.declare_parameter('standoff', 0.05)             # m, gripper to object
        self.declare_parameter('pitches', [0.35, 0.0, 0.8, 1.2])  # rad, down, in order of preference
        self.declare_parameter('nominal_arm', 0.275)         # m, arm extension when driving up
        self.declare_parameter('arm_tolerance', 0.05)        # m beyond that, to save driving up
        self.declare_parameter('staging_distance', 0.3)      # m, final approach with the arm raised
        self.declare_parameter('max_straight_drive', 2.5)    # m, without Nav2
        # The arm is retracted first for base motions bigger than these, and for Nav2.
        self.declare_parameter('retract_drive_distance', 0.5)  # m
        self.declare_parameter('retract_turn_angle', 0.5)      # rad
        self.declare_parameter('linear_speed', 0.056)        # m/s, base, lift and arm
        self.declare_parameter('turn_speed', 0.2)            # rad/s, base
        self.declare_parameter('wrist_speed', 0.53)          # rad/s
        self.declare_parameter('min_clearance', 0.1)         # m, with obstacle avoidance
        self.declare_parameter('scan_topic', '/scan_filtered')
        self.declare_parameter('nav2_timeout', 120.0)        # s
        self.declare_parameter('odom_frame', 'wheel_odom')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('driver_node', '/stretch_driver')
        self.declare_parameter('trajectory_action', '/follow_joint_trajectory')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        # What the collision monitor listens to; it forwards what is safe to cmd_vel_topic.
        self.declare_parameter('monitored_cmd_vel_topic', '/cmd_vel_nav')
        self.declare_parameter('collision_monitor_node', '/collision_monitor')

        self.planner = PregraspPlanner(
            standoff=self.param('standoff'),
            nominal_arm=self.param('nominal_arm'),
            arm_tolerance=self.param('arm_tolerance'),
            pitches=self.param('pitches'),
            use_calibrated_urdf=self.param('use_calibrated_urdf'),
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        group = ReentrantCallbackGroup()

        self.joints = {}
        self.joints_stamp = None
        self.is_homed = None
        self.is_runstopped = None
        self.obstacles = None        # (N, 2) in the odometry frame
        self.obstacles_stamp = None  # when the last usable scan arrived
        self.scan_received = None    # when the last scan arrived, usable or not
        self.scan_problem = None     # why the last scan was not usable
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 1,
                                 callback_group=group)
        self.create_subscription(Bool, '/is_homed',
                                 lambda m: setattr(self, 'is_homed', m.data), latched,
                                 callback_group=group)
        self.create_subscription(Bool, '/is_runstopped',
                                 lambda m: setattr(self, 'is_runstopped', m.data), latched,
                                 callback_group=group)

        self.create_subscription(LaserScan, self.param('scan_topic'), self.on_scan,
                                 qos_profile_sensor_data, callback_group=group)

        self.cmd_vel_pub = self.create_publisher(Twist, self.param('cmd_vel_topic'), 1)
        self.monitored_cmd_vel_pub = self.create_publisher(
            Twist, self.param('monitored_cmd_vel_topic'), 1)

        driver = self.param('driver_node')
        self.set_driver_params = self.create_client(
            SetParameters, f'{driver}/set_parameters', callback_group=group)
        self.get_driver_params = self.create_client(
            GetParameters, f'{driver}/get_parameters', callback_group=group)
        self.get_monitor_state = self.create_client(
            GetState, f"{self.param('collision_monitor_node')}/get_state", callback_group=group)
        self.trajectory_client = ActionClient(
            self, FollowJointTrajectory, self.param('trajectory_action'), callback_group=group)
        self.nav2_client = ActionClient(
            self, NavigateToPose, '/navigate_to_pose', callback_group=group)

        self.busy = threading.Lock()
        self.server = ActionServer(
            self, MoveToPregrasp, '~/move_to_pregrasp',
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )

    def param(self, name):
        return self.get_parameter(name).value

    # ---- robot state ----

    def on_joint_states(self, message):
        positions = dict(zip(message.name, message.position))
        if 'lift_joint' not in positions:
            return  # published by something other than the driver
        self.joints = {
            'lift': positions['lift_joint'],
            'arm': sum(p for n, p in positions.items() if n.startswith('arm_l')),
            **{n: positions.get(f'{n}_joint', 0.0) for n in ('wrist_yaw', 'wrist_pitch', 'wrist_roll')},
        }
        self.joints_stamp = time.monotonic()

    def on_scan(self, scan):
        self.scan_received = time.monotonic()
        # The collision monitor ignores scans whose stamps are off like this, and then stops the
        # base. The lidars stamp scans with their own clocks, which PTP keeps in step.
        age = (self.get_clock().now() - Time.from_msg(scan.header.stamp)).nanoseconds * 1e-9
        if abs(age) > SCAN_STALE_AFTER:
            when = f'{age:.1f} s old' if age > 0 else f'stamped {-age:.1f} s in the future'
            self.scan_problem = (f'Lidar scans are {when}: check that the lidar clocks are '
                                 'synchronized with PTP')
            self.get_logger().warning(self.scan_problem, throttle_duration_sec=10.0)
            return
        try:
            # Where the robot was when the scan was taken, not where it is now.
            transform = self.tf_buffer.lookup_transform(
                self.param('odom_frame'), scan.header.frame_id, Time.from_msg(scan.header.stamp),
                timeout=Duration(seconds=0.1))
        except tf2_ros.TransformException as e:
            self.scan_problem = f'Cannot use lidar scans: {e}'
            self.get_logger().warning(self.scan_problem, throttle_duration_sec=10.0)
            return
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        angles = scan.angle_min + scan.angle_increment * np.arange(len(ranges))
        seen = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        points = ranges[seen, None] * np.column_stack(
            [np.cos(angles[seen]), np.sin(angles[seen]), np.zeros(seen.sum())])
        self.obstacles = transform_points(transform_to_matrix(transform.transform), points)[:, :2]
        self.obstacles_stamp = time.monotonic()
        self.scan_problem = None

    def check_scans(self):
        """
        Raise if obstacle avoidance has no recent lidar scan to go on.

        Without one the collision monitor holds the base still, which would otherwise look
        like something blocking it.
        """
        now = time.monotonic()
        if self.obstacles_stamp is not None and now - self.obstacles_stamp <= SCAN_STALE_AFTER:
            return
        if self.scan_received is None or now - self.scan_received > SCAN_STALE_AFTER:
            raise PregraspFailed(
                f"No lidar scans on {self.param('scan_topic')}, which obstacle avoidance needs. "
                'Check that the lidars are running')
        raise PregraspFailed(
            f"{self.scan_problem or 'Lidar scans cannot be used'}. Obstacle avoidance needs them")

    def clearance(self, base, velocity, gripper_tip):
        """Return the gap to what is ahead of a base at (x, y, yaw) in the odometry frame."""
        self.check_scans()
        c, s = math.cos(base[2]), math.sin(base[2])
        # Row vectors times this is the inverse rotation.
        points = (self.obstacles - base[:2]) @ np.array([[c, -s], [s, c]])
        return clearance_ahead(points, velocity, gripper_tip)

    def gripper_tip(self):
        """Return (x, y) of the gripper in the base's frame, with the joints where they are."""
        grasp = self.planner.kinematics.forward(StretchJointPositions(**self.joints), GRASP_FRAME)
        return grasp.translation[:2]

    def check_robot(self):
        """Raise if the robot cannot be moved now."""
        if self.joints_stamp is None or time.monotonic() - self.joints_stamp > STALE_AFTER:
            raise PregraspFailed('No joint states: the robot driver is not running')
        if self.is_runstopped:
            raise PregraspFailed('The robot is run-stopped')
        if self.is_homed is False:
            raise PregraspFailed('The robot is not homed')

    def lookup(self, target_frame, source_frame):
        try:
            return self.tf_buffer.lookup_transform(
                target_frame, source_frame, Time(), timeout=Duration(seconds=0.5))
        except tf2_ros.TransformException as e:
            raise PregraspFailed(f'No transform from {source_frame} to {target_frame}: {e}')

    def odom_to_base(self):
        """Return base_footprint in the odometry frame as a 4x4 matrix."""
        transform = self.lookup(self.odom_frame, BASE_FRAME)
        age = self.get_clock().now() - Time.from_msg(transform.header.stamp)
        if age > Duration(seconds=STALE_AFTER):
            raise PregraspFailed('Odometry has stopped')
        return transform_to_matrix(transform.transform)

    def base_pose(self):
        """Return (x, y, yaw) of the base in the odometry frame."""
        matrix = self.odom_to_base()
        return (matrix[0, 3], matrix[1, 3], yaw_of(matrix))

    # ---- goal handling ----

    def on_goal(self, _):
        # Acquired here, not in execute(), so a second goal cannot slip in between.
        if not self.busy.acquire(blocking=False):
            self.get_logger().warning('Rejecting a goal: already moving to a pre-grasp pose')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, goal_handle):
        result = MoveToPregrasp.Result()
        self.goal_handle = goal_handle
        try:
            self.move_to_pregrasp(goal_handle.request, result)
            result.success = True
            result.message = 'At the pre-grasp pose'
            goal_handle.succeed()
        except PregraspCanceled:
            result.message = 'Canceled'
            goal_handle.canceled()
        except (PregraspFailed, PlanningError) as e:
            result.message = str(e)
            goal_handle.abort()
        except Exception as e:
            self.get_logger().error(traceback.format_exc())
            result.message = f'Unexpected error: {e!r}'
            goal_handle.abort()
        finally:
            self.busy.release()
            self.get_logger().info(f'Pre-grasp: {result.message}')
        return result

    def stage(self, text):
        self.check_canceled()
        self.get_logger().info(f'Pre-grasp: {text}')
        self.goal_handle.publish_feedback(MoveToPregrasp.Feedback(stage=text))

    def check_canceled(self):
        if self.goal_handle.is_cancel_requested:
            raise PregraspCanceled()

    def option(self, value, name):
        if value == MoveToPregrasp.Goal.DEFAULT:
            return self.param(name)
        return value == MoveToPregrasp.Goal.ENABLE

    def speed_limits(self, goal):
        speeds = {}
        for name in ('linear_speed', 'turn_speed', 'wrist_speed'):
            speeds[name] = getattr(goal, name) or self.param(name)
            if not (math.isfinite(speeds[name]) and speeds[name] > 0):
                raise PregraspFailed(f'{name} must be positive')
        return speeds

    def move_to_pregrasp(self, goal, result):
        self.odom_frame = self.param('odom_frame')
        use_nav2 = self.option(goal.use_nav2, 'use_nav2')
        use_avoidance = self.option(goal.use_obstacle_avoidance, 'use_obstacle_avoidance')
        staging_distance = self.param('staging_distance')
        self.speeds = self.speed_limits(goal)

        self.stage('planning')
        self.check_robot()
        if use_avoidance:
            self.check_collision_monitor()
            self.check_scans()
        self.use_avoidance = use_avoidance
        self.base_pub = self.monitored_cmd_vel_pub if use_avoidance else self.cmd_vel_pub

        # The target and goals are kept in the odometry frame while the base moves.
        p = goal.target.point
        to_odom = transform_to_matrix(
            self.lookup(self.odom_frame, goal.target.header.frame_id).transform)
        target = transform_points(to_odom, np.array([[p.x, p.y, p.z]]))[0]

        plan = self.plan(target)
        x, y, z = self.in_base(target)
        self.get_logger().info(
            f'Object at ({x:.2f}, {y:.2f}, {z:.2f}) from the base, driving '
            f'{math.hypot(plan.base[0], plan.base[1]):.2f} m, arm at {plan.joints["arm"]:.2f} m')
        if plan.drives and not use_nav2:
            self.check_drive_distance(plan)
        self.fill_pregrasp_pose(result, target, plan)
        self.set_position_mode()

        if self.joints['arm'] > 0.02 and self.is_big_motion(plan, use_nav2):
            self.stage('retracting arm')
            self.move_joints({'arm': 0.0})

        if plan.drives and use_nav2:
            self.stage('navigating to the object')
            self.navigate(compose_2d(self.base_pose(), self.staging_pose(plan, staging_distance)))
            # Nav2 stops within its goal tolerance, so plan again from where it got to.
            plan = self.plan(target)
            if plan.drives:
                self.check_drive_distance(plan)
            self.fill_pregrasp_pose(result, target, plan)

        start = self.base_pose()
        heading = start[2] + plan.heading
        final = compose_2d(start, plan.base)
        if plan.drives:
            self.stage('driving to the object')
            try:
                self.drive_to(compose_2d(start, self.staging_pose(plan, staging_distance)),
                              guard_gripper=True)
            except Blocked:
                # It may just be the gripper that is at the edge of the table. If so, the base
                # can go on once the arm is raised. Further away, something else is in the way.
                x, y, _ = relative_2d(self.base_pose(), final)
                if math.hypot(x, y) > staging_distance + GRIPPER_OVERHANG + self.joints['arm']:
                    plan = self.plan_from_here(target, heading, plan.pitch)
                    final = None
        else:
            self.stage('turning to the object')
            self.drive_to(final)

        self.stage('raising arm')
        self.move_joints({k: v for k, v in plan.joints.items() if k != 'arm'})

        if plan.drives and final is not None:
            self.stage('approaching the object')
            try:
                self.drive_to(final)
            except Blocked:
                pass  # the arm may still reach: the planning below decides

        # The base is never exactly where it was sent. Make up for that with the arm.
        plan = self.plan_from_here(target, heading, plan.pitch)
        self.fill_pregrasp_pose(result, target, plan)
        if abs(plan.base[2]) > ANGLE_TOLERANCE:
            self.stage('turning to the object')
            self.drive_to(compose_2d(self.base_pose(), plan.base))
            plan = self.plan_from_here(target, heading, plan.pitch)
        self.stage('extending arm')
        self.move_joints({k: v for k, v in plan.joints.items() if k != 'arm'})
        self.move_joints({'arm': plan.joints['arm']})

    # ---- planning ----

    def plan(self, target):
        return self.planner.plan(self.in_base(target))

    def plan_from_here(self, target, heading, pitch):
        """Plan without driving, for a base that has got as close as it will."""
        heading = heading - self.base_pose()[2]
        pitches = [pitch] + [p for p in self.planner.pitches if p != pitch]
        plan = self.planner.plan_in_place(self.in_base(target), heading, pitches)
        if plan is None:
            raise Blocked('The robot could not get close enough: something is in the way')
        return plan

    def in_base(self, target):
        return transform_points(np.linalg.inv(self.odom_to_base()), target[None])[0]

    def is_big_motion(self, plan, use_nav2):
        """
        Whether the base moves far enough that the arm should be retracted first.

        An extended arm sweeps a wide arc as the base turns, and nothing checks what it sweeps
        through. Nav2 does not know about the arm at all, and its path is not known beforehand.
        """
        distance = math.hypot(plan.base[0], plan.base[1]) if plan.drives else 0.0
        return ((plan.drives and use_nav2)
                or distance > self.param('retract_drive_distance')
                or abs(plan.base[2]) > self.param('retract_turn_angle'))

    def staging_pose(self, plan, distance):
        """
        Where to raise the arm: up to `distance` short of the final base pose.

        Relative to the base, like `plan.base`. Only as far back as the robot already is, so
        it never backs away just to come forward again.
        """
        c, s = math.cos(plan.heading), math.sin(plan.heading)
        forward = plan.base[0] * c + plan.base[1] * s
        back = min(distance, max(forward, 0.0))
        return (plan.base[0] - back * c, plan.base[1] - back * s, plan.base[2])

    def check_drive_distance(self, plan):
        distance = math.hypot(plan.base[0], plan.base[1])
        limit = self.param('max_straight_drive')
        if distance > limit:
            raise PregraspFailed(
                f'The object is too far to drive to without navigation ({distance:.1f} m, '
                f'the limit is {limit:.1f} m)')

    def fill_pregrasp_pose(self, result, target, plan):
        base = self.odom_to_base()
        pose = self.planner.pregrasp_pose(self.in_base(target), plan.heading, plan.pitch)
        position = transform_points(base, pose.translation[None])[0]
        q = pin.Quaternion(base[:3, :3] @ pose.rotation)
        message = PoseStamped()
        message.header.frame_id = self.odom_frame
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x, message.pose.position.y, message.pose.position.z = map(float, position)
        o = message.pose.orientation
        o.x, o.y, o.z, o.w = q.x, q.y, q.z, q.w
        result.pregrasp_pose = message

    # ---- motion ----

    def wait(self, future, timeout, what, check=True):
        """Wait for a future while watching for a cancel and a run-stop. Returns its result."""
        deadline = time.monotonic() + timeout
        while not future.done():
            if check:
                self.check_canceled()
                self.check_robot()
            if time.monotonic() > deadline:
                raise PregraspFailed(f'Timed out waiting for {what}')
            time.sleep(0.02)
        return future.result()

    def check_collision_monitor(self):
        hint = 'Start it, or turn off obstacle avoidance'
        if not self.get_monitor_state.wait_for_service(timeout_sec=2.0):
            raise PregraspFailed(f'The collision monitor is not running. {hint}')
        state = self.wait(self.get_monitor_state.call_async(GetState.Request()), 3.0,
                          'the collision monitor')
        if state.current_state.id != State.PRIMARY_STATE_ACTIVE:
            raise PregraspFailed(f'The collision monitor is not active. {hint}')

    def set_position_mode(self):
        """Put the driver in the mode that accepts base velocities and joint positions."""
        names = [f'joint_mode.{joint}_joint' for joint in JOINT_SPEEDS]
        request = SetParameters.Request(parameters=[
            Parameter(name, value=value).to_parameter_msg()
            for name, value in [('mode', 'active')] + [(n, 'position') for n in names]])
        if not self.set_driver_params.wait_for_service(timeout_sec=2.0):
            raise PregraspFailed('The robot driver is not running')
        response = self.wait(self.set_driver_params.call_async(request), 15.0, 'the robot driver')
        for parameter, outcome in zip(request.parameters, response.results):
            if not outcome.successful:
                raise PregraspFailed(f'The driver refused to set {parameter.name}: {outcome.reason}')
        # A joint that was moving goes through a 'settling' mode first.
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            values = self.wait(self.get_driver_params.call_async(
                GetParameters.Request(names=names)), 5.0, 'the robot driver').values
            if all(v.type == ParameterType.PARAMETER_STRING and v.string_value == 'position'
                   for v in values):
                return
            time.sleep(0.1)
        raise PregraspFailed('The arm did not switch to position control')

    def run_action(self, client, goal, timeout, what):
        """Run a goal on another action server. Cancels it if this goal ends early."""
        if not client.wait_for_server(timeout_sec=2.0):
            raise PregraspFailed(f'{what} is not available')
        sent = client.send_goal_async(goal)
        try:
            handle = self.wait(sent, 5.0, what)
        except Exception:
            # It may yet be accepted, after this has stopped looking.
            sent.add_done_callback(
                lambda f: f.result() and f.result().accepted and f.result().cancel_goal_async())
            raise
        if not handle.accepted:
            raise PregraspFailed(f'{what} rejected the goal')
        outcome = handle.get_result_async()
        try:
            return self.wait(outcome, timeout, what)
        except Exception:
            handle.cancel_goal_async()
            try:
                self.wait(outcome, 3.0, f'{what} to stop', check=False)
            except PregraspFailed as e:
                self.get_logger().error(str(e))
            raise

    def move_joints(self, targets):
        speeds = {name: self.speeds[JOINT_SPEEDS[name]] for name in targets}
        # The driver goes by the velocities; the duration only tells it when to give up.
        duration = 1.0 + max(abs(position - self.joints[name]) / speeds[name]
                             for name, position in targets.items())
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [f'{name}_joint' for name in targets]
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[float(p) for p in targets.values()],
            velocities=[float(v) for v in speeds.values()],
            time_from_start=Duration(seconds=duration).to_msg())]
        outcome = self.run_action(self.trajectory_client, goal, duration + 35.0, 'The arm')
        if (outcome.status != GoalStatus.STATUS_SUCCEEDED
                or outcome.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
            raise PregraspFailed(f'The arm could not move: {outcome.result.error_string or "interrupted"}')

    def navigate(self, pose):
        """Send Nav2 to (x, y, yaw) in the odometry frame."""
        transform = transform_to_matrix(
            self.lookup(self.param('map_frame'), self.odom_frame).transform)
        x, y, yaw = compose_2d((transform[0, 3], transform[1, 3], yaw_of(transform)), pose)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.param('map_frame')
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        outcome = self.run_action(self.nav2_client, goal, self.param('nav2_timeout'), 'Navigation')
        if outcome.status != GoalStatus.STATUS_SUCCEEDED:
            raise PregraspFailed('Navigation could not get to the object')

    def drive_to(self, goal, guard_gripper=False):
        """
        Drive to (x, y, yaw) in the odometry frame: turn first, then go straight there.

        The base is omnidirectional, so once it faces the right way it needs no more turning.
        Raises Blocked if it stops getting closer, as it does when the collision monitor
        holds it back. With obstacle avoidance, also if it gets within `min_clearance` of
        something ahead of the base or, with `guard_gripper`, of the gripper.
        """
        gripper_tip = self.gripper_tip() if guard_gripper else None
        min_clearance = self.param('min_clearance')
        max_linear, max_angular = self.speeds['linear_speed'], self.speeds['turn_speed']
        ramp = 0.0
        turning = True
        best, best_time = math.inf, time.monotonic()
        try:
            while True:
                self.check_canceled()
                self.check_robot()
                if self.use_avoidance:
                    self.check_scans()  # turning too: the collision monitor stops that as well
                base = self.base_pose()
                x, y, yaw = relative_2d(base, goal)
                distance = math.hypot(x, y)
                if turning and abs(yaw) < ANGLE_TOLERANCE:
                    turning, best = False, math.inf
                if not turning and distance < POSITION_TOLERANCE and abs(yaw) < 2 * ANGLE_TOLERANCE:
                    return

                error = abs(yaw) if turning else distance + abs(yaw)
                if error < best - 0.01:
                    best, best_time = error, time.monotonic()
                elif time.monotonic() - best_time > 3.0:
                    raise Blocked('Something is blocking the robot')

                ramp = min(ramp + CONTROL_PERIOD / 0.5, 1.0)
                twist = Twist()
                if abs(yaw) > ANGLE_TOLERANCE / 2:
                    speed = min(max(1.2 * abs(yaw), 0.06), max_angular)
                    twist.angular.z = math.copysign(speed * ramp, yaw)
                if not turning and distance > POSITION_TOLERANCE / 2:
                    speed = min(max(1.0 * distance, 0.03), max_linear) * ramp
                    if self.use_avoidance:
                        room = self.clearance(base, (x, y), gripper_tip) - min_clearance
                        if room <= 0.0:
                            raise Blocked('Something is in the way')
                        speed = min(speed, max(room, 0.02))
                    twist.linear.x = speed * x / distance
                    twist.linear.y = speed * y / distance
                self.base_pub.publish(twist)
                time.sleep(CONTROL_PERIOD)
        finally:
            self.base_pub.publish(Twist())


def main():
    rclpy.init()
    node = PregraspServer()
    # An executing goal holds one thread; its clients' callbacks need others.
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
