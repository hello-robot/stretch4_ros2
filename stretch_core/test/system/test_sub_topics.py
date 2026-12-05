from collections.abc import Generator
import time

from common.client_nodes.mock_subscriber import MockSubscriberNode
from common.client_nodes.param_client import ParamClient
from common.launch_descriptions import stretch_driver_ld
from geometry_msgs.msg import Twist
import pytest
from sensor_msgs.msg import JointState


@pytest.fixture
def subscriber_node() -> Generator[MockSubscriberNode, None, None]:
    """
    Create and yield a MockSubscriberNode, stopping it on teardown.

    Yields:
        An active MockSubscriberNode instance.
    """
    node = MockSubscriberNode('odom_sub_node')
    yield node
    node.stop()


@pytest.fixture
def param_client() -> Generator[ParamClient, None, None]:
    """
    Create and yield a ParamClient, destroying it on teardown.

    Yields:
        An active ParamClient instance.
    """
    node = ParamClient('cmd_vel_param_client')
    yield node
    node.destroy_node()


def drive_and_get_speed(pub, subscriber_node: MockSubscriberNode, twist: Twist) -> float:
    """Publish ``twist`` on /cmd_vel for 1.5 s, then return the base's forward speed from odom."""
    for _ in range(15):
        pub.publish(twist)
        time.sleep(0.1)
    assert subscriber_node.wait_for_message('odom', timeout=2.0), "Failed to receive odom"
    return subscriber_node.latest_msgs['odom'].twist.twist.linear.x


@pytest.mark.launch(fixture=stretch_driver_ld)
def test_twist_moves_base(
    require_homed_robot: None,
    subscriber_node: MockSubscriberNode,
    param_client: ParamClient,
) -> None:
    """
    Test that a Twist on /cmd_vel drives the base in active mode, and still does after
    setting the deprecated 'position' mode.

    'position' is no longer a driver mode: the driver stays in 'active' and only puts the
    arm joints in position control, so the base keeps following /cmd_vel.

    Args:
        require_homed_robot: Fixture ensuring the robot is homed before motion tests.
        subscriber_node: Mock subscriber node fixture.
        param_client: Parameter client node fixture.
    """
    node = param_client
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    t = Twist()
    t.linear.x = 0.05

    try:
        # 1. ACTIVE MODE (the default): the base moves
        speed = drive_and_get_speed(pub, subscriber_node, t)
        assert speed > 0.005, f"Base did not move in active mode! Vel: {speed}"

        # Stop before the next check
        pub.publish(Twist())
        time.sleep(1.0)

        # 2. DEPRECATED 'position' MODE: mapped to active, so the base still moves
        assert node.set_parameter('mode', 'position'), "Failed to set deprecated position mode"
        speed = drive_and_get_speed(pub, subscriber_node, t)
        assert speed > 0.005, f"Base did not move after setting deprecated position mode! Vel: {speed}"
    finally:
        pub.publish(Twist())


@pytest.mark.launch(fixture=stretch_driver_ld)
def test_battery_topic_reception(subscriber_node):
    """
    Test receiving battery messages
    """
    subscriber_node.wait_for_message('battery', timeout=2.0)

    battery_msg = subscriber_node.latest_msgs.get('battery')
    assert battery_msg is not None, "Failed to receive battery state"
    assert battery_msg.voltage > 0.0, "Battery voltage should be greater than 0"
    assert battery_msg.percentage > 0.0, "Battery percentage should be greater than 0"

@pytest.mark.launch(fixture=stretch_driver_ld)
def test_diagnostic_topic_reception(subscriber_node):
    """
    Test receiving diagnostic messages
    """
    subscriber_node.wait_for_message('diagnostics', timeout=2.0)
    
    diag_msg = subscriber_node.latest_msgs.get('diagnostics')
    assert diag_msg is not None, "Failed to receive diagnostics state"
    assert len(diag_msg.status) > 0, "Diagnostic array is empty"
    
    # Check that we received safe_motion_manager and sentry_manager
    names = [s.name for s in diag_msg.status]
    assert 'safety_layer/safe_motion_manager' in names, "Missing safe_motion_manager diagnostics"
    assert 'safety_layer/sentry_manager' in names, "Missing sentry_manager diagnostics"


LIFT_TEST_VELOCITY = 0.02  # m/s; a few cm of lift travel over the whole test


def lift_position(subscriber_node: MockSubscriberNode) -> float:
    """The lift's latest position (m) from /joint_states."""
    assert subscriber_node.wait_for_message('joint_states', timeout=2.0), "Failed to receive joint_states"
    msg = subscriber_node.latest_msgs['joint_states']
    return msg.position[msg.name.index('lift_joint')]


def lift_travel_between(subscriber_node: MockSubscriberNode, start_s: float, end_s: float) -> float:
    """Sleep until ``start_s`` after now, then return how far the lift moved (m) up to ``end_s``."""
    time.sleep(start_s)
    start = lift_position(subscriber_node)
    time.sleep(end_s - start_s)
    return lift_position(subscriber_node) - start


@pytest.mark.launch(fixture=stretch_driver_ld)
def test_velocity_timeout(
    require_homed_robot: None,
    subscriber_node: MockSubscriberNode,
    param_client: ParamClient,
) -> None:
    """
    Test that a single /joint_velocity_cmd stops the joint after velocity_timeout, and that with
    enable_velocity_timeout false the joint keeps moving.

    Args:
        require_homed_robot: Fixture ensuring the robot is homed before motion tests.
        subscriber_node: Mock subscriber node fixture.
        param_client: Parameter client node fixture.
    """
    node = param_client
    pub = node.create_publisher(JointState, '/joint_velocity_cmd', 10)
    up = JointState(name=['lift_joint'], velocity=[LIFT_TEST_VELOCITY])
    timeout_s = node.get_parameters(['velocity_timeout'])['velocity_timeout']

    try:
        assert node.set_parameter('joint_mode.lift_joint', 'velocity'), "Failed to put the lift in velocity mode"
        time.sleep(1.0)  # let the publisher connect, so the one message isn't lost

        # 1. Timeout on (the default): one command, then silence, and the lift stops
        assert node.set_parameter('enable_velocity_timeout', True)
        pub.publish(up)
        travel = lift_travel_between(subscriber_node, timeout_s + 0.7, timeout_s + 1.7)
        assert abs(travel) < 0.003, f"Lift still moving {timeout_s + 0.7:.1f} s after its only velocity command (moved {travel:.4f} m)"

        # 2. Timeout off: the same single command keeps the lift moving
        assert node.set_parameter('enable_velocity_timeout', False)
        pub.publish(up)
        travel = lift_travel_between(subscriber_node, timeout_s + 0.7, timeout_s + 1.2)
        assert travel > 0.003, f"Lift stopped with enable_velocity_timeout false (moved {travel:.4f} m)"
    finally:
        pub.publish(JointState(name=['lift_joint'], velocity=[0.0]))
        node.set_parameter('enable_velocity_timeout', True)
        node.set_parameter('joint_mode.lift_joint', 'position')
