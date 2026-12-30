import contextlib
import time
import unittest.mock as mock
from collections.abc import Callable, Iterator

import rclpy
from hello_helpers.joy_conversion import (
    STRETCH_JOY_FRAME_ID,
    get_default_gamepad_state,
    unpack_gamepad_state_to_joy,
)
from hello_helpers.velocity_change_reason import get_reason
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger
from stretch4_body.core.robot_params import RobotParams
from stretch4_body.core.velocity_change import NO_CHANGE
from stretch_core.stretch_driver import StretchDriver


def _configure_mock_robot(mock_inst: mock.MagicMock) -> None:
    """
    Give a mocked RobotClient the status and params StretchDriver reads at startup.

    Args:
        mock_inst: The mocked stretch4_body.robot.robot_client.RobotClient instance.
    """
    mock_inst.startup.return_value = True
    # Per-joint fields the driver's diagnostics read.
    joint_diagnostics = {
        'at_limit': False,
        'soft_motion_limits': [None, None],
        'braking_distance': 0.0,
        'in_collision_stop': False,
    }
    mock_inst.status = {
        'server': {
            'lease_holder': 'ros2_driver',
            'lease_holder_priority': 1,
            'lease_expiry': 0.0,
        },
        'omnibase': {'x': 0.0, 'y': 0.0, 'theta': 0.0, 'x_vel': 0.0, 'y_vel': 0.0, 'theta_vel': 0.0},
        'lift': {'motor': {'pos_calibrated': 1, 'is_mg_moving': 0}, 'pos': 0.0, 'vel': 0.0, 'effort': 0.0,
                 **joint_diagnostics},
        'arm': {'motor': {'is_mg_moving': 0, 'effort_pct': 0.0}, 'pos': 0.0, 'vel': 0.0, 'effort': 0.0,
                **joint_diagnostics},
        'power_periph': {
            'runstop_event': 0,
            'voltage': 26.0,
            'battery_current': 1.0,
            'temp': 30.0,
            'battery_soc': 100.0,
            'charger_is_charging': False,
            'adapter_voltage_present': True,
        },
        'end_of_arm': {
            'wrist_yaw': {'pos': 0.0, 'vel': 0.0, 'effort': 0.0},
            'wrist_pitch': {'pos': 0.0, 'vel': 0.0, 'effort': 0.0},
            'wrist_roll': {'pos': 0.0, 'vel': 0.0, 'effort': 0.0},
        },
    }
    mock_inst.routines.status = {'active_routine': 'routine_nop'}
    mock_inst.params = {'tool': 'tool_none'}
    # The driver reads joint limits, motion profiles and tool metadata from robot_params;
    # those come from this robot's parameter files, which need no hardware.
    mock_inst.robot_params = RobotParams.get_params()[1]


@contextlib.contextmanager
def _mock_driver(end_of_arm_joints: list[str] | None = None) -> Iterator[tuple[StretchDriver, mock.MagicMock]]:
    """
    Create a StretchDriver on a mocked RobotClient, and destroy it afterwards.

    Args:
        end_of_arm_joints: The end of arm's joints, which become command joints.

    Yields:
        The driver and the mocked RobotClient instance.
    """
    with mock.patch('stretch4_body.robot.robot_client.RobotClient') as MockRobot:
        mock_inst = MockRobot.return_value
        _configure_mock_robot(mock_inst)
        if end_of_arm_joints is not None:
            mock_inst.end_of_arm.joints = end_of_arm_joints
        driver = StretchDriver()
        try:
            yield driver, mock_inst
        finally:
            driver.destroy_node()


def test_driver_control_loop_benchmark(benchmark) -> None:
    """
    Benchmark the python-side StretchDriver control loop iteration latency with mocked hardware.

    Args:
        benchmark: The pytest-benchmark fixture.
    """
    with _mock_driver() as (driver, _robot):
        def single_loop_tick() -> None:
            driver.control_loop()

        benchmark(single_loop_tick)


WRISTS = ['wrist_yaw', 'wrist_pitch', 'wrist_roll']


def _stop(driver: StretchDriver) -> Trigger.Response:
    """Call the stop_the_robot service's callback, as the service does."""
    return driver.stop_the_robot_callback(Trigger.Request(), Trigger.Response())


def _assert_stop_queued(robot: mock.MagicMock, times: int) -> None:
    """Assert the base and every homed joint were commanded to stop `times` times."""
    assert robot.omnibase.hard_stop.call_count == times
    assert robot.lift.move_by.call_args_list == [mock.call(0.0)] * times
    assert robot.arm.move_by.call_args_list == [mock.call(0.0)] * times
    held = [c.args[0] for c in robot.end_of_arm.hold_position.call_args_list]
    assert sorted(held) == sorted(WRISTS * times)


def test_stop_the_robot_stops_actuators_trajectories_and_publishes_event() -> None:
    """stop_the_robot stops homed actuators, ends trajectory goals and publishes stop_the_robot_event."""
    with _mock_driver(WRISTS) as (driver, robot):
        driver.stop_event_pub = mock.MagicMock()
        driver.trajectory_server._latest_goal_id = b'goal'

        response = _stop(driver)

        assert response.success
        _assert_stop_queued(robot, 1)
        robot.routines.cancel_routine.assert_not_called()  # no routine running
        assert driver.trajectory_server._latest_goal_id is None
        driver.stop_event_pub.publish.assert_called_once()


def _run_routine_stopped_midway(
    driver: StretchDriver, routine: mock.MagicMock, service: Callable
) -> Trigger.Response:
    """
    Call a routine's service with stop_the_robot called while the routine runs.

    Args:
        driver: The driver.
        routine: The mocked stretch_body routine the service runs.
        service: The service's callback.

    Returns:
        The service's response.
    """
    def run_and_get_stopped(*args, **kwargs):
        _stop(driver)
        return False, 1
    routine.side_effect = run_and_get_stopped
    return service(Trigger.Request(), Trigger.Response())


def test_stow_canceled_stops_actuators_and_restores_mode() -> None:
    """stop_the_robot during stowing cancels the routine, stops the robot again after it and reports the cancel."""
    with _mock_driver(WRISTS) as (driver, robot):
        response = _run_routine_stopped_midway(
            driver, robot.routines.routine_robot_stow, driver.stow_the_robot_callback)

        robot.routines.cancel_routine.assert_called_once_with(do_push=False)
        assert not response.success
        assert response.message == 'Stowing routine canceled.'
        # Once by stop_the_robot, then again after the routine ends
        _assert_stop_queued(robot, 2)
        assert driver.robot_mode() == 'active'


def test_home_canceled_stops_actuators_and_restores_mode() -> None:
    """stop_the_robot during homing cancels the routine, stops the robot again after it and reports the cancel."""
    with _mock_driver(WRISTS) as (driver, robot):
        response = _run_routine_stopped_midway(
            driver, robot.routines.routine_robot_home, driver.home_the_robot_callback)

        robot.routines.cancel_routine.assert_called_once_with(do_push=False)
        assert not response.success
        assert response.message == 'Homing routine canceled.'
        _assert_stop_queued(robot, 2)
        assert driver.robot_mode() == 'active'


def test_seat_into_dock_canceled_freewheels_and_restores_mode() -> None:
    """stop_the_robot during seating cancels the routine, freewheels the base after it and reports the cancel."""
    with _mock_driver(WRISTS) as (driver, robot):
        response = _run_routine_stopped_midway(
            driver, robot.routines.routine_blind_dock, driver.seat_into_dock_callback)

        robot.routines.cancel_routine.assert_called_once_with(do_push=False)
        assert not response.success
        assert response.message == 'Seating into dock canceled.'
        robot.omnibase.enable_freewheel_mode.assert_called_once()
        assert driver.robot_mode() == 'active'


def test_cancel_does_not_carry_over_to_next_routine() -> None:
    """A routine after a canceled one runs normally and reports success."""
    with _mock_driver(WRISTS) as (driver, robot):
        _run_routine_stopped_midway(driver, robot.routines.routine_robot_stow, driver.stow_the_robot_callback)

        robot.routines.routine_robot_stow.side_effect = None
        robot.routines.routine_robot_stow.return_value = (True, 2)
        response = driver.stow_the_robot_callback(Trigger.Request(), Trigger.Response())

        assert response.success
        assert response.message == 'Stowed.'


def _send_lift_velocity_then_go_quiet(driver: StretchDriver, quiet_s: float) -> None:
    """Send the lift one velocity command, as `ros2 topic pub --once` would, then make it
    `quiet_s` seconds old."""
    driver.set_parameters([Parameter('joint_mode.lift_joint', Parameter.Type.STRING, 'velocity')])
    assert driver.check_and_set_vel('lift_joint', 0.02)
    driver._velocity_command_times['lift_joint'] = driver.get_clock().now() - Duration(seconds=quiet_s)


def _last_lift_velocity(robot: mock.MagicMock) -> float:
    """The velocity of the latest lift.set_velocity call."""
    return robot.lift.set_velocity.call_args.args[0]


def test_velocity_timeout_stops_joint_after_client_goes_quiet() -> None:
    """A joint whose last velocity command is older than velocity_timeout is stopped, and stays stopped."""
    with _mock_driver() as (driver, robot):
        _send_lift_velocity_then_go_quiet(driver, quiet_s=1.0)  # velocity_timeout defaults to 0.5 s

        driver._stop_timed_out_velocities()

        assert _last_lift_velocity(robot) == 0.0
        # The control loop's re-sends now repeat the stop, not the old velocity
        robot.lift.set_velocity.reset_mock()
        driver.velocity_commands['lift_joint']['last_sent'] -= Duration(seconds=1.0)
        driver.push_robot_command()
        assert all(c.args[0] == 0.0 for c in robot.lift.set_velocity.call_args_list)


def test_velocity_timeout_keeps_recent_command() -> None:
    """A velocity command younger than velocity_timeout keeps the joint moving."""
    with _mock_driver() as (driver, robot):
        _send_lift_velocity_then_go_quiet(driver, quiet_s=0.1)

        driver._stop_timed_out_velocities()

        assert _last_lift_velocity(robot) == 0.02
        assert 'lift_joint' in driver._velocity_command_times


def test_velocity_timeout_can_be_disabled() -> None:
    """With enable_velocity_timeout false, a joint keeps its last velocity however old."""
    with _mock_driver() as (driver, robot):
        driver.set_parameters([Parameter('enable_velocity_timeout', Parameter.Type.BOOL, False)])
        _send_lift_velocity_then_go_quiet(driver, quiet_s=10.0)

        driver._stop_timed_out_velocities()

        assert _last_lift_velocity(robot) == 0.02


def test_wrist_velocity_uses_velocity_mode() -> None:
    """A wrist joint in velocity mode is sent to end_of_arm.set_velocity, not move_by."""
    with _mock_driver(end_of_arm_joints=['wrist_yaw', 'wrist_pitch', 'wrist_roll']) as (driver, robot):
        driver.set_parameters([Parameter('joint_mode.wrist_yaw_joint', Parameter.Type.STRING, 'velocity')])

        assert driver.check_and_set_vel('wrist_yaw_joint', 0.5)
        driver.push_robot_command()
        assert robot.end_of_arm.set_velocity.call_args.args[:2] == ('wrist_yaw', 0.5)

        assert driver.check_and_set_vel('wrist_yaw_joint', 0.0)
        driver.push_robot_command()
        assert robot.end_of_arm.set_velocity.call_args.args[:2] == ('wrist_yaw', 0.0)
        robot.end_of_arm.move_by.assert_not_called()


def test_velocity_changes_published() -> None:
    """A joint that is slowed down is listed with the velocity requested, the velocity sent and
    the reason. It is removed once it gets the velocity requested. stretch4_body reports each
    joint's change in its own status['velocity_change'], and NO_CHANGE while there is none."""
    with _mock_driver(WRISTS) as (driver, robot):
        lift, wrist_yaw = robot.status['lift'], robot.status['end_of_arm']['wrist_yaw']

        def changes(lift_change: dict = NO_CHANGE, wrist_yaw_change: dict = NO_CHANGE) -> dict:
            lift['velocity_change'], wrist_yaw['velocity_change'] = dict(lift_change), dict(wrist_yaw_change)
            msg = driver.get_velocity_changes(robot.status, driver.get_clock().now().to_msg())
            assert all(v.interface_names == ['requested', 'sent', 'reason'] for v in msg.interface_values)
            return {joint: (get_reason(v.values[2]), *v.values[:2])
                    for joint, v in zip(msg.joint_names, msg.interface_values, strict=True)}

        driver.set_parameters([Parameter('joint_mode.lift_joint', Parameter.Type.STRING, 'velocity')])
        limit = driver.get_parameter('joint_limit.lift_joint.velocity').value
        braking = {'requested': limit, 'sent': 0.1, 'reason': 'limit_brake', 'ts': 0.0}

        driver.check_and_set_vel('lift_joint', 0.05)
        assert changes() == {}
        assert changes(braking) == {'lift_joint': ('LIMIT_BRAKE', limit, 0.1)}

        driver.check_and_set_vel('lift_joint', 2.0)
        assert changes() == {'lift_joint': ('MAX_SPEED', 2.0, limit)}
        assert changes(braking) == {'lift_joint': ('LIMIT_BRAKE', 2.0, 0.1)}
        assert changes({**braking, 'reason': 'added_later'}) == {'lift_joint': ('UNKNOWN', 2.0, 0.1)}

        driver.check_and_set_vel('lift_joint', 0.05)
        assert changes() == {}

        # The wrist joints report in their own status, under end_of_arm
        contact = {'requested': 0.5, 'sent': 0.0, 'reason': 'guarded_contact', 'ts': 0.0}
        assert changes(wrist_yaw_change=contact) == {'wrist_yaw_joint': ('GUARDED_CONTACT', 0.5, 0.0)}

        # A stretch4_body without velocity_change in the joint status reports nothing
        del lift['velocity_change'], wrist_yaw['velocity_change']
        assert driver.get_velocity_changes(robot.status, driver.get_clock().now().to_msg()).joint_names == []


def test_teleop_left_trigger_slows_joints() -> None:
    """In teleop mode, the gamepad's left trigger slows the joints down."""
    with _mock_driver() as (driver, robot):
        driver.gamepad_teleop.use_devices['lift'] = True
        speeds = []
        for trigger in (0.0, 1.0):
            state = get_default_gamepad_state()
            state.update(top_pad_pressed=True, left_trigger_pulled=trigger)
            joy = unpack_gamepad_state_to_joy(state)
            joy.header.frame_id = STRETCH_JOY_FRAME_ID
            driver.handle_joy(joy)
            speeds.append(robot.lift.set_velocity.call_args.args[0])
        assert 0 < speeds[1] < 0.5 * speeds[0]


def test_acceleration_limits_set_at_startup() -> None:
    """The driver's startup set_parameters call fills in every joint_limit.*.acceleration
    with stretch4_body's max acceleration; the trajectory server otherwise falls back to 12.0."""
    with _mock_driver(end_of_arm_joints=['wrist_yaw', 'wrist_pitch', 'wrist_roll']) as (driver, robot):
        params = robot.robot_params
        expected = {f"joint_limit.{joint}.acceleration": driver._accel(params[backend]['motion']['max'])
                    for joint, backend in driver.joint_backends.items()}
        expected["joint_limit.omnibase.linear.acceleration"] = params['omnibase']['motion']['max']['accel_xy_m']
        expected["joint_limit.omnibase.angular.acceleration"] = params['omnibase']['motion']['max']['accel_w_r']
        assert len(expected) == 7  # lift, arm, three wrist joints, base linear and angular
        for name, value in expected.items():
            assert driver.get_parameter(name).value == value, name


def test_acceleration_limit_rejects_non_positive_values() -> None:
    """joint_limit.*.acceleration, for a joint or the base, accepts a positive value and
    rejects zero or less."""
    with _mock_driver() as (driver, _):
        for name in ("joint_limit.lift_joint.acceleration", "joint_limit.omnibase.linear.acceleration"):
            assert driver.set_parameters([Parameter(name, Parameter.Type.DOUBLE, 0.5)])[0].successful, name
            for bad in (0.0, -1.0):
                assert not driver.set_parameters([Parameter(name, Parameter.Type.DOUBLE, bad)])[0].successful, \
                    f"{name} = {bad}"
            assert driver.get_parameter(name).value == 0.5, name


def test_joint_jog_converter_sends_wrist_velocities() -> None:
    """A wrist JointJog on the deprecated joint_vel topic is forwarded as a velocity, in velocity
    mode, and stopped after its duration; a gripper one stays a position command."""
    from control_msgs.msg import JointJog
    from stretch_core.joint_jog_converter import JointJogConverter

    if not rclpy.ok():
        rclpy.init()
    node = JointJogConverter()
    try:
        node.vel_pub, node.pos_pub = mock.Mock(), mock.Mock()
        node._joint_modes = {'wrist_yaw_joint': 'velocity', 'gripper_joint': 'position'}
        node._gripper_position = 0.1

        node.joint_jog_callback(JointJog(
            joint_names=['wrist_yaw_joint', 'gripper_joint'], velocities=[0.3, 0.2], duration=0.1))
        sent = node.vel_pub.publish.call_args.args[0]
        assert (sent.name, list(sent.velocity)) == (['wrist_yaw_joint'], [0.3])
        assert node.pos_pub.publish.call_args.args[0].name == ['gripper_joint']

        time.sleep(0.2)
        node.watchdog_callback()
        sent = node.vel_pub.publish.call_args.args[0]
        assert (sent.name, list(sent.velocity)) == (['wrist_yaw_joint'], [0.0])
    finally:
        node.destroy_node()
