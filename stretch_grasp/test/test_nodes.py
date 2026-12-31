"""Tests of the nodes against a fake robot. Nothing here can reach a real one."""

import math
import os
import threading
import time

# Before rclpy: a running robot on the usual domain must not hear these commands.
os.environ['ROS_DOMAIN_ID'] = '87'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'

from action_msgs.msg import GoalStatus  # noqa: E402
from control_msgs.action import FollowJointTrajectory  # noqa: E402
import cv2  # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from lifecycle_msgs.srv import GetState  # noqa: E402
from nav2_msgs.action import NavigateToPose  # noqa: E402
import numpy as np  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.action import ActionClient, ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile  # noqa: E402
from sensor_msgs.msg import (  # noqa: E402
    CameraInfo,
    CompressedImage,
    JointState,
    LaserScan,
    PointCloud2,
    PointField,
)
from sensor_msgs_py.point_cloud2 import create_cloud  # noqa: E402
from std_msgs.msg import Bool, Header  # noqa: E402
from stretch4_kinematics import StretchJointPositions  # noqa: E402
import tf2_ros  # noqa: E402

from stretch_core.vision.vision_topics import VisionTopics  # noqa: E402
from stretch_grasp.action import MoveToPregrasp  # noqa: E402
from stretch_grasp.srv import DepthMap, PixelToPoint, PointToPixel  # noqa: E402
from stretch_grasp_nodes.geometry import compose_2d  # noqa: E402
from stretch_grasp_nodes.planner import GRASP_FRAME  # noqa: E402
from stretch_grasp_nodes.pregrasp_server import PregraspServer  # noqa: E402
from stretch_grasp_nodes.rgbd_lookup import RGBDLookup  # noqa: E402

JOINTS = ['lift_joint', 'arm_joint', 'wrist_yaw_joint', 'wrist_pitch_joint', 'wrist_roll_joint']
PERIOD = 0.02
MAP_TO_ODOM = (3.0, -1.0, 0.7)
ENABLE, DISABLE = MoveToPregrasp.Goal.ENABLE, MoveToPregrasp.Goal.DISABLE


def transform(parent, child, pose=(0.0, 0.0, 0.0), z=0.0, stamp=None):
    message = TransformStamped()
    message.header.frame_id, message.child_frame_id = parent, child
    if stamp is not None:
        message.header.stamp = stamp
    message.transform.translation.x, message.transform.translation.y = float(pose[0]), float(pose[1])
    message.transform.translation.z = z
    message.transform.rotation.z = math.sin(pose[2] / 2)
    message.transform.rotation.w = math.cos(pose[2] / 2)
    return message


class FakeRobot(Node):
    """The driver, collision monitor, Nav2 and sensors, as far as the nodes can tell."""

    def __init__(self):
        super().__init__('stretch_driver')
        self.declare_parameter('mode', 'active')
        for joint in JOINTS:
            self.declare_parameter(f'joint_mode.{joint}', 'velocity')
        group = ReentrantCallbackGroup()
        self.reset()
        self.tf = tf2_ros.TransformBroadcaster(self)
        self.static_tf = tf2_ros.StaticTransformBroadcaster(self)
        camera = transform('base_footprint', 'camera')  # x right, y down, z forward, 1 m up
        camera.transform.translation.z = 1.0
        q = camera.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        self.static_tf.sendTransform([
            camera, transform('map', 'wheel_odom', MAP_TO_ODOM),
            transform('base_footprint', 'lidar_left_link', z=0.5),
        ])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.homed_pub = self.create_publisher(Bool, '/is_homed', latched)
        self.homed_pub.publish(Bool(data=True))
        self.runstop_pub = self.create_publisher(Bool, '/is_runstopped', latched)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 1)
        self.scan_pub = self.create_publisher(LaserScan, '/scan_filtered', qos_profile_sensor_data)
        self.create_timer(0.1, self.publish_scan, callback_group=group)
        self.create_subscription(Twist, '/cmd_vel', lambda m: self.on_twist(m, False), 1)
        self.create_subscription(Twist, '/cmd_vel_nav', lambda m: self.on_twist(m, True), 1)
        self.create_service(GetState, '/collision_monitor/get_state', self.monitor_state)
        self.arm = ActionServer(
            self, FollowJointTrajectory, '/follow_joint_trajectory', self.move_arm,
            callback_group=group, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.nav2 = ActionServer(
            self, NavigateToPose, '/navigate_to_pose', self.navigate,
            callback_group=group, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(PERIOD, self.step, callback_group=group)

    def reset(self):
        self.base = (0.5, 0.2, 0.4)
        self.joints = dict(zip(JOINTS, [0.4, 0.1, 1.0, 0.0, 0.0]))
        self.twist = (Twist(), 0.0)
        self.topics_used = set()
        self.max_x = math.inf       # where the collision monitor stops the base, in odometry x
        self.monitor_active = True
        self.table = None           # (x, y, heading): its edge is through x, y, across heading
        self.closest = math.inf     # the base ever got to it
        self.has_lidar = True
        self.scan_offset = 0.0      # s added to scan stamps, as a lidar clock that is off would
        self.nav_goals = []
        self.events = []
        self.speeds = {}            # last speed asked of each joint
        self.max_twist = (0.0, 0.0)  # fastest the base was driven and turned

    def monitor_state(self, _, response):
        response.current_state.id = 3 if self.monitor_active else 2
        return response

    def on_twist(self, message, monitored):
        if any((message.linear.x, message.linear.y, message.angular.z)):
            self.topics_used.add('monitored' if monitored else 'direct')
        self.max_twist = (max(self.max_twist[0], math.hypot(message.linear.x, message.linear.y)),
                          max(self.max_twist[1], abs(message.angular.z)))
        if monitored and self.base[0] > self.max_x:
            message = Twist()
        self.twist = (message, time.monotonic())

    def step(self):
        twist, stamp = self.twist
        if time.monotonic() - stamp < 0.5:
            self.base = compose_2d(self.base, (
                twist.linear.x * PERIOD, twist.linear.y * PERIOD, twist.angular.z * PERIOD))
        now = self.get_clock().now().to_msg()
        self.tf.sendTransform(transform('wheel_odom', 'base_footprint', self.base, stamp=now))
        names, positions = [], []
        for name, position in self.joints.items():
            links = [f'arm_l{i}_joint' for i in range(1, 5)] if name == 'arm_joint' else [name]
            names += links
            positions += [position / len(links)] * len(links)
        message = JointState(name=names, position=positions)
        message.header.stamp = now
        self.joint_pub.publish(message)

    def publish_scan(self):
        if not self.has_lidar:
            return
        scan = LaserScan(angle_min=-math.pi, angle_max=math.pi, angle_increment=math.radians(0.5),
                         range_min=0.1, range_max=30.0)
        scan.header.frame_id = 'base_footprint'
        scan.header.stamp = (self.get_clock().now()
                             + Duration(seconds=self.scan_offset)).to_msg()
        angles = scan.angle_min + scan.angle_increment * np.arange(721)
        ranges = np.full(721, np.inf)
        if self.table is not None:
            x, y, heading = self.table
            distance = (x - self.base[0]) * math.cos(heading) + (y - self.base[1]) * math.sin(heading)
            self.closest = min(self.closest, distance - 0.25)
            facing = np.cos(angles + self.base[2] - heading)
            ranges[facing > 0.1] = distance / facing[facing > 0.1]
        scan.ranges = ranges.tolist()
        self.scan_pub.publish(scan)

    def move_arm(self, handle):
        trajectory = handle.request.trajectory
        assert all(self.get_parameter(f'joint_mode.{n}').value == 'position'
                   for n in trajectory.joint_names)
        self.events.append(('arm', tuple(trajectory.joint_names), self.base))
        self.speeds.update(zip(trajectory.joint_names, trajectory.points[0].velocities, strict=True))
        for _ in range(10):
            time.sleep(0.02)
            if handle.is_cancel_requested:
                self.events.append(('arm canceled',))
                handle.canceled()
                return FollowJointTrajectory.Result()
        self.joints.update(zip(trajectory.joint_names, trajectory.points[0].positions))
        time.sleep(0.05)
        handle.succeed()
        return FollowJointTrajectory.Result()

    def navigate(self, handle):
        pose = handle.request.pose.pose
        self.nav_goals.append(handle.request.pose.header.frame_id)
        goal = (pose.position.x, pose.position.y, 2 * math.atan2(pose.orientation.z, pose.orientation.w))
        time.sleep(0.3)
        if handle.is_cancel_requested:
            self.events.append(('nav canceled',))
            handle.canceled()
            return NavigateToPose.Result()
        # Undo map -> odom, and stop as far off as Nav2's goal tolerance allows.
        mx, my, myaw = MAP_TO_ODOM
        inverse = compose_2d((0, 0, -myaw), (-mx, -my, 0))
        self.base = compose_2d(compose_2d(inverse, goal), (0.15, 0.12, 0.25))
        time.sleep(0.1)
        handle.succeed()
        return NavigateToPose.Result()


class Rig:
    """The fake robot, the nodes under test and a client, all spinning."""

    def __init__(self):
        rclpy.init()
        self.robot = FakeRobot()
        self.server = PregraspServer(parameter_overrides=[
            Parameter('use_calibrated_urdf', value=False),
            Parameter('linear_speed', value=0.6), Parameter('turn_speed', value=1.5)])
        # The fake camera is in none of the places that the real robot's are calibrated to.
        self.lookup = RGBDLookup(parameter_overrides=[Parameter('camera_extrinsics_file', value='')])
        self.client = Node('client')
        self.action = ActionClient(self.client, MoveToPregrasp, '/stretch_grasp/move_to_pregrasp')
        self.executor = MultiThreadedExecutor(num_threads=12)
        for node in (self.robot, self.server, self.lookup, self.client):
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        assert self.action.wait_for_server(timeout_sec=10.0)
        time.sleep(0.5)

    def close(self):
        self.executor.shutdown()
        rclpy.shutdown()
        self.thread.join(timeout=5.0)

    @staticmethod
    def wait(future, timeout=40.0):
        deadline = time.monotonic() + timeout
        while not future.done():
            assert time.monotonic() < deadline, 'timed out'
            time.sleep(0.01)
        return future.result()

    def send(self, target, stages=None, **options):
        goal = MoveToPregrasp.Goal(**options)
        goal.target.header.frame_id = 'wheel_odom'
        goal.target.point.x, goal.target.point.y, goal.target.point.z = target
        feedback = (lambda m: stages.append(m.feedback.stage)) if stages is not None else None
        return self.wait(self.action.send_goal_async(goal, feedback_callback=feedback))

    def run(self, target, **options):
        return self.wait(self.send(target, **options).get_result_async())

    def gripper_error(self, target):
        """How far the point `standoff` ahead of the gripper is from the target."""
        q = {n[:-len('_joint')]: p for n, p in self.robot.joints.items()}
        grasp = self.server.planner.kinematics.forward(StretchJointPositions(**q), GRASP_FRAME)
        tip = grasp.translation + self.server.planner.standoff * grasp.rotation[:, 0]
        x, y, _ = compose_2d(self.robot.base, (tip[0], tip[1], 0.0))
        return float(np.linalg.norm(np.array([x, y, tip[2]]) - target))


@pytest.fixture(scope='module')
def running():
    rig = Rig()
    yield rig
    rig.close()


@pytest.fixture
def rig(running):
    running.robot.reset()
    running.robot.homed_pub.publish(Bool(data=True))
    running.robot.runstop_pub.publish(Bool(data=False))
    running.robot.set_parameters(
        [Parameter(f'joint_mode.{j}', value='velocity') for j in JOINTS])
    time.sleep(0.3)
    return running


NEAR, REACHABLE, FAR = (1.2, 0.5, 0.8), (1.5, 0.5, 0.8), (2.3, 1.2, 0.75)


def test_reach_in_place(rig):
    outcome = rig.run(NEAR)
    assert outcome.result.success, outcome.result.message
    assert rig.gripper_error(NEAR) < 0.03
    assert rig.robot.base[:2] == pytest.approx((0.5, 0.2), abs=0.01)


def test_drives_up_instead_of_reaching_far(rig):
    outcome = rig.run(REACHABLE)
    assert outcome.result.success, outcome.result.message
    assert rig.gripper_error(REACHABLE) < 0.03
    assert rig.robot.joints['arm_joint'] == pytest.approx(0.275, abs=0.04)


@pytest.mark.parametrize('speeds, expected', [
    ({}, (0.6, 1.5, 0.53)),  # the parameters
    ({'linear_speed': 0.15, 'turn_speed': 0.5, 'wrist_speed': 1.4}, (0.15, 0.5, 1.4))])
def test_speed_limits(rig, speeds, expected):
    outcome = rig.run(REACHABLE, **speeds)
    assert outcome.result.success, outcome.result.message
    linear, turn, wrist = expected
    assert rig.robot.speeds == {
        n: pytest.approx(wrist if 'wrist' in n else linear) for n in JOINTS}
    assert rig.robot.max_twist[0] <= linear + 1e-6 and rig.robot.max_twist[1] <= turn + 1e-6


def test_refuses_a_bad_speed(rig):
    outcome = rig.run(NEAR, linear_speed=-0.1)
    assert not outcome.result.success and 'linear_speed' in outcome.result.message
    assert rig.robot.events == []


def test_drive_without_nav2_through_the_collision_monitor(rig):
    outcome = rig.run(FAR)
    assert outcome.result.success, outcome.result.message
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert rig.gripper_error(FAR) < 0.03
    assert rig.robot.topics_used == {'monitored'}
    assert rig.robot.nav_goals == []
    # Retracted before a long drive, raised short of the final pose, extended last.
    retract, raised, *_, extend = [e for e in rig.robot.events if e[0] == 'arm']
    assert retract[1] == ('arm_joint',) and extend[1] == ('arm_joint',)
    assert 'lift_joint' in raised[1]
    assert math.dist(raised[2][:2], extend[2][:2]) == pytest.approx(0.3, abs=0.05)


@pytest.mark.parametrize('relative, retracts', [
    ((0.75, 0.1, 0.8), False),   # in reach, turning a little
    ((1.1, 0.0, 0.8), False),    # a short drive straight ahead
    ((-0.7, 0.2, 0.9), True),    # in reach, but behind the robot: a big turn
    ((2.0, 0.5, 0.8), True),     # a long drive
])
def test_retracts_the_arm_only_for_big_motions(rig, relative, retracts):
    x, y, _ = compose_2d(rig.robot.base, (relative[0], relative[1], 0.0))
    target = (x, y, relative[2])
    stages = []
    outcome = rig.wait(rig.send(target, stages=stages).get_result_async())
    assert outcome.result.success, outcome.result.message
    assert rig.gripper_error(target) < 0.03
    assert ('retracting arm' in stages) == retracts


def test_drive_without_avoidance(rig):
    rig.robot.monitor_active = False
    outcome = rig.run(FAR, use_obstacle_avoidance=DISABLE)
    assert outcome.result.success, outcome.result.message
    assert rig.gripper_error(FAR) < 0.03
    assert rig.robot.topics_used == {'direct'}


def test_drive_with_nav2(rig):
    far = (4.5, 2.0, 0.75)
    outcome = rig.run(far, use_nav2=ENABLE)
    assert outcome.result.success, outcome.result.message
    assert rig.robot.nav_goals == ['map']
    assert rig.gripper_error(far) < 0.03


def test_refuses_a_long_drive_without_nav2(rig):
    outcome = rig.run((6.0, 2.0, 0.75))
    assert not outcome.result.success and 'too far' in outcome.result.message
    assert rig.robot.events == [] and rig.robot.topics_used == set()


def test_refuses_without_an_active_collision_monitor(rig):
    rig.robot.monitor_active = False
    outcome = rig.run(FAR)
    assert not outcome.result.success and 'collision monitor' in outcome.result.message
    assert rig.robot.events == []


def test_blocked_short_of_the_object(rig):
    rig.robot.max_x = 0.8
    outcome = rig.run(FAR)
    assert outcome.status == GoalStatus.STATUS_ABORTED
    assert 'in the way' in outcome.result.message
    assert [e[1] for e in rig.robot.events] == [('arm_joint',)]  # only the retraction


def test_blocked_within_reach_makes_up_for_it_with_the_arm(rig):
    rig.robot.max_x = 1.45
    outcome = rig.run(FAR)
    assert outcome.result.success, outcome.result.message
    assert rig.gripper_error(FAR) < 0.03


def table_in_front_of(target, robot, depth):
    """Return the edge of a table that `target` is `depth` behind."""
    heading = math.atan2(target[1] - robot.base[1], target[0] - robot.base[0])
    return (target[0] - depth * math.cos(heading), target[1] - depth * math.sin(heading), heading)


def test_stops_short_of_the_table_and_reaches_over_it(rig):
    rig.robot.table = table_in_front_of(FAR, rig.robot, 0.65)  # past where the base would go
    outcome = rig.run(FAR)
    assert outcome.result.success, outcome.result.message
    assert rig.gripper_error(FAR) < 0.03
    assert 0.07 < rig.robot.closest < 0.15
    assert rig.robot.joints['arm_joint'] > 0.33


def test_does_not_touch_a_table_it_cannot_reach_over(rig):
    rig.robot.table = table_in_front_of(FAR, rig.robot, 1.2)
    outcome = rig.run(FAR)
    assert not outcome.result.success and 'in the way' in outcome.result.message
    # The gripper sticks out in front of the base, and stops first.
    assert 0.3 < rig.robot.closest < 0.5
    assert [e[1] for e in rig.robot.events] == [('arm_joint',)]


def test_ignores_obstacles_without_avoidance(rig):
    rig.robot.table = table_in_front_of(FAR, rig.robot, 1.2)
    outcome = rig.run(FAR, use_obstacle_avoidance=DISABLE)
    assert outcome.result.success, outcome.result.message


def test_refuses_to_move_without_lidar(rig):
    rig.robot.has_lidar = False
    time.sleep(1.6)
    outcome = rig.run(NEAR)  # only turns: the collision monitor would stop that too
    assert not outcome.result.success and 'No lidar scans' in outcome.result.message
    assert not rig.robot.events and not rig.robot.topics_used


@pytest.mark.parametrize('offset, expected', [(20.0, 'in the future'), (-5.0, 's old')])
def test_refuses_to_move_with_mistimed_scans(rig, offset, expected):
    rig.robot.scan_offset = offset
    time.sleep(1.6)
    outcome = rig.run(FAR)
    assert not outcome.result.success and expected in outcome.result.message
    assert 'PTP' in outcome.result.message
    assert not rig.robot.events and not rig.robot.topics_used


def test_stops_when_scans_stop(rig):
    stages = []
    handle = rig.send(FAR, stages=stages)
    deadline = time.monotonic() + 20
    while 'driving to the object' not in stages and time.monotonic() < deadline:
        time.sleep(0.01)
    rig.robot.has_lidar = False
    outcome = rig.wait(handle.get_result_async())
    assert not outcome.result.success and 'No lidar scans' in outcome.result.message
    time.sleep(0.1)
    base = rig.robot.base
    time.sleep(0.3)
    assert rig.robot.base == base


def test_cancel_while_driving(rig):
    stages = []
    handle = rig.send(FAR, stages=stages)
    deadline = time.monotonic() + 20
    while not rig.robot.topics_used and time.monotonic() < deadline:
        time.sleep(0.01)
    second = rig.send(NEAR)
    assert not second.accepted  # one at a time
    rig.wait(handle.cancel_goal_async())
    outcome = rig.wait(handle.get_result_async())
    assert outcome.status == GoalStatus.STATUS_CANCELED
    time.sleep(0.1)
    base = rig.robot.base
    time.sleep(0.3)
    assert rig.robot.base == base
    assert 'driving to the object' in stages


@pytest.mark.parametrize('target, options, expected, event', [
    (NEAR, {}, 'raising arm', ('arm canceled',)),
    (FAR, {'use_nav2': ENABLE}, 'navigating to the object', ('nav canceled',))])
def test_cancel_reaches_the_arm_and_nav2(rig, target, options, expected, event):
    stages = []
    handle = rig.send(target, stages=stages, **options)
    deadline = time.monotonic() + 10
    while expected not in stages and time.monotonic() < deadline:
        time.sleep(0.005)
    time.sleep(0.05)
    rig.wait(handle.cancel_goal_async())
    assert rig.wait(handle.get_result_async()).status == GoalStatus.STATUS_CANCELED
    assert event in rig.robot.events


def test_runstop_ends_the_motion(rig):
    handle = rig.send(FAR)
    time.sleep(1.5)
    rig.robot.runstop_pub.publish(Bool(data=True))
    outcome = rig.wait(handle.get_result_async())
    assert not outcome.result.success and 'run-stopped' in outcome.result.message


def test_refuses_when_not_homed(rig):
    rig.robot.homed_pub.publish(Bool(data=False))
    time.sleep(0.2)
    outcome = rig.run(NEAR)
    assert not outcome.result.success and 'not homed' in outcome.result.message


# ---- pixel lookup ----

def publish_sensors(rig):
    """Publish a wall 2 m ahead of the robot with a box 1.5 m ahead, in lidar and depth."""
    node = rig.client
    if not hasattr(rig, 'sensor_pubs'):
        rig.sensor_pubs = [node.create_publisher(t, topic, qos_profile_sensor_data) for t, topic in [
            (PointCloud2, VisionTopics.lidar_points('left')),
            (CameraInfo, VisionTopics.camera_info('right')),
            (CameraInfo, VisionTopics.gripper_camera_info('right')),
            (CompressedImage, VisionTopics.gripper_compressed_depth('stereo'))]]
        time.sleep(0.5)
    y, z = np.mgrid[-1:1:0.02, -0.4:1:0.02]
    wall = np.stack([np.full(y.size, 2.0), y.ravel(), z.ravel()], axis=1)
    box = (abs(y) < 0.1) & (abs(z - 0.5) < 0.1)  # 0.5 above the lidar is 1 m above the floor
    points = np.concatenate([wall, np.stack([np.full(box.sum(), 1.5), y[box], z[box]], axis=1)])
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate('xyz')]
    cloud = create_cloud(Header(frame_id='lidar_left_link'), fields, points.astype(np.float32))

    def info(width, height, f):
        message = CameraInfo(width=width, height=height, distortion_model='plumb_bob', d=[0.0] * 5,
                             k=[f, 0.0, width / 2, 0.0, f, height / 2, 0.0, 0.0, 1.0])
        message.header.frame_id = 'camera'
        return message

    depth = np.full((400, 640), 700, dtype=np.uint16)
    png = cv2.imencode('.png', depth)[1].tobytes()
    messages = [cloud, info(1920, 1200, 500.0), info(640, 400, 400.0),
                CompressedImage(format='16UC1; compressedDepth png', data=bytes(12) + png)]
    for publisher, message in zip(rig.sensor_pubs, messages):
        publisher.publish(message)
    time.sleep(0.2)


def pixel_to_point(rig, **request):
    client = rig.client.create_client(PixelToPoint, '/rgbd_lookup/pixel_to_point')
    assert client.wait_for_service(timeout_sec=5.0)
    return rig.wait(client.call_async(PixelToPoint.Request(**request)), 5.0)


@pytest.mark.parametrize('request_, expected', [
    (dict(camera='head_right', u=960.0, v=600.0), (1.5, 0.0, 1.0)),
    (dict(camera='head_right', u=0.5, v=0.5, normalized=True), (1.5, 0.0, 1.0)),
    (dict(camera='head_right', u=960.0 + 100, v=600.0), (2.0, -0.4, 1.0)),  # past the box
    (dict(camera='gripper', u=0.5, v=0.5, normalized=True), (0.7, 0.0, 1.0)),
])
def test_pixel_to_point(rig, request_, expected):
    publish_sensors(rig)
    response = pixel_to_point(rig, **request_)
    assert response.success, response.message
    assert response.point.header.frame_id == 'wheel_odom'
    assert 0.0 < response.error < 0.05
    x, y, _ = compose_2d(rig.robot.base, (expected[0], expected[1], 0.0))
    p = response.point.point
    assert (p.x, p.y, p.z) == pytest.approx((x, y, expected[2]), abs=0.05)


def test_pixel_to_point_failures(rig):
    publish_sensors(rig)
    for request, reason in [
        (dict(camera='nose'), 'Unknown camera'),
        (dict(camera='head_left', u=1.0, v=1.0), 'No camera info'),
        (dict(camera='head_right', u=5000.0, v=1.0), 'outside'),
        (dict(camera='head_right', u=1900.0, v=600.0), 'No depth'),
    ]:
        response = pixel_to_point(rig, **request)
        assert not response.success and reason in response.message
    time.sleep(1.2)
    response = pixel_to_point(rig, camera='head_right', u=960.0, v=600.0)
    assert not response.success  # the data is stale now


@pytest.mark.parametrize('camera, center, beside', [('head_right', 1.5, 2.2), ('gripper', 0.7, 0.71)])
def test_depth_map(rig, camera, center, beside):
    publish_sensors(rig)
    client = rig.client.create_client(DepthMap, '/rgbd_lookup/depth_map')
    assert client.wait_for_service(timeout_sec=5.0)
    response = rig.wait(client.call_async(DepthMap.Request(camera=camera, columns=33, rows=21)), 10.0)
    assert response.success, response.message
    distance = np.array(response.distance).reshape(21, 33) * 0.02
    error = np.array(response.error).reshape(21, 33)
    assert distance[10, 16] == pytest.approx(center, abs=0.03) and 0 < error[10, 16] <= 5
    assert distance[10, 20] == pytest.approx(beside, abs=0.05)
    if camera == 'head_right':
        assert distance[10, 0] == 0  # past the end of the wall
    assert not rig.wait(client.call_async(DepthMap.Request(camera=camera)), 5.0).success


def point_to_pixel(rig, point, frame='wheel_odom', **request):
    client = rig.client.create_client(PointToPixel, '/rgbd_lookup/point_to_pixel')
    assert client.wait_for_service(timeout_sec=5.0)
    message = PointToPixel.Request(**request)
    message.point.header.frame_id = frame
    message.point.point.x, message.point.point.y, message.point.point.z = (float(c) for c in point)
    return rig.wait(client.call_async(message), 5.0)


def test_point_to_pixel(rig):
    publish_sensors(rig)
    ahead = compose_2d(rig.robot.base, (1.5, 0.0, 0.0))[:2] + (1.0,)  # in the middle of the image
    left = compose_2d(rig.robot.base, (1.5, 0.3, 0.0))[:2] + (1.0,)
    behind = compose_2d(rig.robot.base, (-1.5, 0.0, 0.0))[:2] + (1.0,)
    now = rig.client.get_clock().now()
    for stamp in (now - Duration(seconds=0.1), now - Duration(seconds=30), now + Duration(seconds=30)):
        response = point_to_pixel(rig, ahead, camera='head_right', stamp=stamp.to_msg())
        assert response.success and response.in_view, response.message
        assert (response.u, response.v) == pytest.approx((960, 600), abs=2)
    response = point_to_pixel(rig, ahead, camera='head_right', normalized=True)
    assert (response.u, response.v) == pytest.approx((0.5, 0.5), abs=1e-3)
    response = point_to_pixel(rig, left, camera='head_right')
    assert response.in_view and response.u == pytest.approx(960 - 500 * 0.3 / 1.5, abs=2)
    assert response.v == pytest.approx(600, abs=2)
    response = point_to_pixel(rig, (0.0, 0.0, 1.0), frame='camera', camera='gripper')
    assert response.in_view and (response.u, response.v) == pytest.approx((320, 200))
    assert not point_to_pixel(rig, behind, camera='head_right').in_view
    response = point_to_pixel(rig, ahead, camera='head_right', stamp=(now + Duration(seconds=0.5)).to_msg())
    assert response.success  # no transforms from then yet: where the camera is now will do
    for request, reason in [(dict(camera='nose'), 'Unknown camera'), (dict(camera='head_left'), 'No camera info')]:
        response = point_to_pixel(rig, ahead, **request)
        assert not response.success and reason in response.message
    response = point_to_pixel(rig, ahead, frame='nowhere', camera='head_right')
    assert not response.success and 'No transform' in response.message


def test_point_to_pixel_follows_the_robot(rig):
    """A point found with pixel_to_point stays where it was in the image until the robot moves."""
    publish_sensors(rig)
    point = pixel_to_point(rig, camera='head_right', u=1100.0, v=500.0).point.point
    target = (point.x, point.y, point.z)
    response = point_to_pixel(rig, target, camera='head_right')
    assert (response.u, response.v) == pytest.approx((1100, 500), abs=3)
    rig.robot.base = compose_2d(rig.robot.base, (0.0, 0.0, 0.1))  # turned left: it moves right
    time.sleep(0.2)
    publish_sensors(rig)
    response = point_to_pixel(rig, target, camera='head_right')
    assert response.in_view and response.u > 1100 + 30


def test_measured_camera_poses_replace_the_urdf(rig, tmp_path):
    """The left and right cameras go by their measured pose in the center camera."""
    path = tmp_path / 'camera_extrinsics.yaml'
    shifted = np.eye(4)
    shifted[0, 3] = 0.5
    path.write_text(f'left_to_center: {np.eye(4).tolist()}\nright_to_center: {shifted.tolist()}\n')
    lookup = rig.lookup
    lookup.set_parameters([Parameter('camera_extrinsics_file', value=str(path))])
    poses = lookup.load_camera_extrinsics()
    assert set(poses) == {'head_left', 'head_right'} and poses['head_right'][0, 3] == 0.5
    path.write_text('left_to_center: 3\n')
    assert lookup.load_camera_extrinsics() == {}
    lookup.set_parameters([Parameter('camera_extrinsics_file', value='')])
