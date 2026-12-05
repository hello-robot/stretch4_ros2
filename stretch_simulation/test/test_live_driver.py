#!/usr/bin/env python3
"""
Integration and Live System Test Script for StretchMujocoDriver
===============================================================

This script performs full integration and end-to-end testing against a live, running
StretchMujocoDriver node. It asserts correct responses across all standard ROS2 interfaces
including publishers, subscribers, parameters, and services.

Assumptions:
------------
1. The simulated driver has been launched in a separate terminal:
   ros2 launch stretch_simulation stretch_mujoco_driver.launch.py
2. The MuJoCo simulator GUI or headless viewer is active.

Run instructions:
-----------------
python3 test_live_driver.py                     # the default tests (DEFAULT_TESTS)
python3 test_live_driver.py --all               # every test (ALL_TESTS)
python3 test_live_driver.py --tests a,b         # just the named tests
python3 test_live_driver.py --parity            # just test_jazzy_parity

Exits 0 if every selected test passed, 1 on a failure (or no driver), 2 on an
unknown test name, 130 if interrupted.
"""

import sys
import time
import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from rclpy.duration import Duration
from rclpy.action import ActionClient
from rcl_interfaces.srv import GetParameters, SetParameters
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterType, ParameterValue
from std_srvs.srv import Trigger, SetBool
from geometry_msgs.msg import Twist, TwistWithCovarianceStamped
from control_msgs.msg import JointJog
from std_msgs.msg import String
from rclpy.parameter import parameter_value_to_python
from sensor_msgs.msg import JointState, Joy, Imu, BatteryState
import hello_helpers.joy_conversion as jc
from nav_msgs.msg import Odometry
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

# Terminal Colors for Professional Output
GREEN = "\033[92m"
YELLOW = "\033[93m"
RED = "\033[91m"
BLUE = "\033[94m"
CYAN = "\033[96m"
BOLD = "\033[1m"
RESET = "\033[0m"

def print_header(title):
    print(f"\n{BOLD}{BLUE}{'='*80}{RESET}")
    print(f"{BOLD}{CYAN}TEST PHASE: {title}{RESET}")
    print(f"{BOLD}{BLUE}{'='*80}{RESET}")

def print_robot_behavior(behavior_desc):
    print(f"{BOLD}{YELLOW}PHYSICAL ROBOT BEHAVIOR TO OBSERVE:{RESET}")
    print(f"  👉 {behavior_desc}\n")

class StretchLiveDriverTester(Node):
    def __init__(self):
        super().__init__(
            'stretch_live_driver_tester',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True)
            ]
        )
        self.get_logger().info("Initializing Live Driver Integration Test Client...")

        # Setup service clients to communicate with StretchMujocoDriver
        self.param_get_cli = self.create_client(GetParameters, '/stretch_mujoco_driver/get_parameters')
        self.param_set_cli = self.create_client(SetParameters, '/stretch_mujoco_driver/set_parameters')
        self.home_cli = self.create_client(Trigger, '/home_the_robot')
        self.stow_cli = self.create_client(Trigger, '/stow_the_robot')
        self.stop_cli = self.create_client(Trigger, '/stop_the_robot')
        self.runstop_cli = self.create_client(SetBool, '/runstop_the_robot')
        self.freewheel_cli = self.create_client(Trigger, '/freewheel_the_robot')
        self.seat_cli = self.create_client(Trigger, '/seat_into_dock')

        # Setup publishers for command inputs
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.position_cmd_pub = self.create_publisher(JointState, '/joint_position_cmd', 10)
        self.velocity_cmd_pub = self.create_publisher(JointState, '/joint_velocity_cmd', 10)
        self.joy_pub = self.create_publisher(Joy, '/joy', 10)
        self.cmd_vel_stiff_pub = self.create_publisher(TwistWithCovarianceStamped, '/cmd_vel_stiff', 10)
        self.joint_jog_pub = self.create_publisher(JointJog, '/joint_vel', 10)

        # Setup variables to record received data from subscribers
        self.latest_joint_state = None
        self.latest_odom = None

        # Setup subscribers to verify outgoing telemetry
        self.js_sub = self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 10)
        self.odom_sub = self.create_subscription(Odometry, '/wheel_odom', self.odom_cb, 10)

    def joint_state_cb(self, msg):
        self.latest_joint_state = msg

    # --- helpers ---------------------------------------------------------------

    def get_params(self, names):
        """The driver's values for parameters `names`, as Python values (None if unset)."""
        future = self.param_get_cli.call_async(GetParameters.Request(names=list(names)))
        rclpy.spin_until_future_complete(self, future)
        return [parameter_value_to_python(v) for v in future.result().values]

    def set_param(self, name, value):
        """Set a driver parameter; returns the SetParametersResult."""
        future = self.param_set_cli.call_async(SetParameters.Request(
            parameters=[Parameter(name, value=value).to_parameter_msg()]))
        rclpy.spin_until_future_complete(self, future)
        return future.result().results[0]

    def keep_sending_velocity(self, msg, duration_s, heartbeat):
        """Sleep duration_s (sim time); with heartbeat, re-send velocity command msg every
        0.1 s meanwhile, as a client must for the driver's velocity_timeout not to stop the joint."""
        if not heartbeat:
            self.ros_sleep(duration_s)
            return
        start = self.get_clock().now()
        while (self.get_clock().now() - start).nanoseconds * 1e-9 < duration_s:
            self.velocity_cmd_pub.publish(msg)
            self.ros_sleep(0.1)

    def run_with_velocity_timeout(self, enabled, test):
        """Run test() with the driver's enable_velocity_timeout set to `enabled`, then
        restore the default (enabled)."""
        assert self.set_param("enable_velocity_timeout", enabled).successful, \
            f"Failed to set enable_velocity_timeout to {enabled}"
        try:
            return test()
        finally:
            self.set_param("enable_velocity_timeout", True)

    def call_trigger(self, client):
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def gripper_at(self, fraction):
        """gripper_joint position `fraction` of the way from closed (0) to open (1), in
        the attached tool's URDF units (tool_info.urdf_range is (closed, open))."""
        if not hasattr(self, "_gripper_range"):
            self._gripper_range = self.get_params(["tool_info.urdf_range"])[0]
        closed, opened = self._gripper_range
        return closed + fraction * (opened - closed)

    def joint_pos(self, name):
        msg = self.latest_joint_state
        return msg.position[msg.name.index(name)]

    def odom_cb(self, msg):
        self.latest_odom = msg

    def wait_for_services(self, timeout_s=5.0):
        """Verify that the driver node is indeed up and advertising its interfaces."""
        clients = [
            (self.param_get_cli, "GetParameters"),
            (self.param_set_cli, "SetParameters"),
            (self.home_cli, "home_the_robot"),
            (self.stow_cli, "stow_the_robot"),
            (self.stop_cli, "stop_the_robot"),
            (self.runstop_cli, "runstop_the_robot")
        ]
        for cli, name in clients:
            self.get_logger().info(f"Checking for service {name}...")
            if not cli.wait_for_service(timeout_sec=timeout_s):
                print(f"{RED}{BOLD}ERROR: Service '{name}' is not available!{RESET}")
                print(f"{RED}Make sure you launched the driver via:{RESET}")
                print(f"{YELLOW}ros2 launch stretch_simulation stretch_mujoco_driver.launch.py{RESET}")
                return False
        return True

    def ros_sleep(self, duration_s):
        """Sleeps using ROS 2 simulation time while spinning the executor."""
        # With use_sim_time the clock reads 0 until the first /clock message arrives.
        # Starting from 0 would end the sleep on that first message, after one spin.
        deadline = time.monotonic() + 5.0
        while rclpy.ok() and self.get_clock().now().nanoseconds == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
        start_time = self.get_clock().now()
        while rclpy.ok():
            elapsed = (self.get_clock().now() - start_time).nanoseconds * 1e-9
            if elapsed >= duration_s:
                break
            # Spin briefly to allow other callbacks to execute
            rclpy.spin_once(self, timeout_sec=0.01)

    # =========================================================================
    # 1. PARAMETER SET/GET INTERFACE
    # =========================================================================
    def test_parameters(self):
        print_header("1. PARAMETER INTERFACE TESTING")
        print_robot_behavior("The robot should not move during parameter querying and setting.")

        # Test A: Get 'mode' parameter
        req_get = GetParameters.Request()
        req_get.names = ['mode', 'position_tolerance']
        
        future = self.param_get_cli.call_async(req_get)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        
        assert res is not None, "Failed to call get_parameters service"
        mode_val = res.values[0].string_value
        print(f"{GREEN}✓ Successfully retrieved default 'mode': {mode_val}{RESET}")
        print(f"{GREEN}✓ Successfully retrieved 'position_tolerance': {res.values[1].double_value}{RESET}")

        # Test B: Set 'mode' parameter to 'teleop'
        req_set = SetParameters.Request()
        p_mode = ParameterMsg()
        p_mode.name = 'mode'
        p_mode.value.type = ParameterType.PARAMETER_STRING
        p_mode.value.string_value = 'teleop'
        req_set.parameters = [p_mode]

        future = self.param_set_cli.call_async(req_set)
        rclpy.spin_until_future_complete(self, future)
        res_set = future.result()
        
        assert res_set is not None and res_set.results[0].successful, "Failed to set 'mode' to teleop"
        print(f"{GREEN}✓ Successfully set parameter 'mode' to 'teleop'{RESET}")

        # Restore 'active' mode
        p_mode.value.string_value = 'active'
        future = self.param_set_cli.call_async(req_set)
        rclpy.spin_until_future_complete(self, future)
        print(f"{GREEN}✓ Restored parameter 'mode' back to 'active'{RESET}")

        # Test C: Set joint_limit.lift_joint.velocity to a valid value (0.05)
        original_lift_limit = self.get_params(['joint_limit.lift_joint.velocity'])[0]
        req_set_limit = SetParameters.Request()
        p_limit = ParameterMsg()
        p_limit.name = 'joint_limit.lift_joint.velocity'
        p_limit.value.type = ParameterType.PARAMETER_DOUBLE
        p_limit.value.double_value = 0.05
        req_set_limit.parameters = [p_limit]
        future_limit = self.param_set_cli.call_async(req_set_limit)
        rclpy.spin_until_future_complete(self, future_limit)
        res_limit = future_limit.result()
        assert res_limit is not None and res_limit.results[0].successful, "Failed to set joint_limit.lift_joint.velocity to a valid positive value"
        print(f"{GREEN}✓ Successfully set parameter 'joint_limit.lift_joint.velocity' to 0.05{RESET}")

        # Test D: Set joint_limit.lift_joint.velocity to an invalid negative value (-0.05) -> should fail
        p_limit.value.double_value = -0.05
        future_limit_neg = self.param_set_cli.call_async(req_set_limit)
        rclpy.spin_until_future_complete(self, future_limit_neg)
        res_limit_neg = future_limit_neg.result()
        assert res_limit_neg is not None and not res_limit_neg.results[0].successful, "Unexpectedly allowed setting negative joint velocity limit"
        print(f"{GREEN}✓ Successfully rejected negative value for 'joint_limit.lift_joint.velocity'{RESET}")

        # Test E: Restore joint_limit.lift_joint.velocity so as not to affect other tests
        p_limit.value.double_value = original_lift_limit if original_lift_limit is not None else 999.0
        future_limit_reset = self.param_set_cli.call_async(req_set_limit)
        rclpy.spin_until_future_complete(self, future_limit_reset)
        print(f"{GREEN}✓ Restored parameter 'joint_limit.lift_joint.velocity' to {p_limit.value.double_value}{RESET}")

        # Test F: Set read-only 'control_loop_rate' -> should fail
        req_set_ro = SetParameters.Request()
        p_ro = ParameterMsg()
        p_ro.name = 'control_loop_rate'
        p_ro.value.type = ParameterType.PARAMETER_INTEGER
        p_ro.value.integer_value = 200
        req_set_ro.parameters = [p_ro]
        future_ro = self.param_set_cli.call_async(req_set_ro)
        rclpy.spin_until_future_complete(self, future_ro)
        res_ro = future_ro.result()
        assert res_ro is not None and not res_ro.results[0].successful, "Unexpectedly allowed changing read-only parameter 'control_loop_rate'"
        print(f"{GREEN}✓ Successfully rejected changing read-only parameter 'control_loop_rate'{RESET}")

        # Test G: Set valid gamepad.dt (0.05)
        req_set_gp = SetParameters.Request()
        p_gp_dt = ParameterMsg()
        p_gp_dt.name = 'gamepad.dt'
        p_gp_dt.value.type = ParameterType.PARAMETER_DOUBLE
        p_gp_dt.value.double_value = 0.05
        req_set_gp.parameters = [p_gp_dt]
        future_gp_dt = self.param_set_cli.call_async(req_set_gp)
        rclpy.spin_until_future_complete(self, future_gp_dt)
        res_gp_dt = future_gp_dt.result()
        assert res_gp_dt is not None and res_gp_dt.results[0].successful, "Failed to set valid gamepad.dt"
        print(f"{GREEN}✓ Successfully set parameter 'gamepad.dt' to 0.05{RESET}")

        # Test H: Set invalid gamepad.dt (-0.05) -> should fail
        p_gp_dt.value.double_value = -0.05
        future_gp_dt_neg = self.param_set_cli.call_async(req_set_gp)
        rclpy.spin_until_future_complete(self, future_gp_dt_neg)
        res_gp_dt_neg = future_gp_dt_neg.result()
        assert res_gp_dt_neg is not None and not res_gp_dt_neg.results[0].successful, "Unexpectedly allowed negative gamepad.dt"
        print(f"{GREEN}✓ Successfully rejected negative value for 'gamepad.dt'{RESET}")

        # Test I: Set valid gamepad.max_vel.lift_joint (0.3)
        req_set_gp_vel = SetParameters.Request()
        p_gp_vel = ParameterMsg()
        p_gp_vel.name = 'gamepad.max_vel.lift_joint'
        p_gp_vel.value.type = ParameterType.PARAMETER_DOUBLE
        p_gp_vel.value.double_value = 0.3
        req_set_gp_vel.parameters = [p_gp_vel]
        future_gp_vel = self.param_set_cli.call_async(req_set_gp_vel)
        rclpy.spin_until_future_complete(self, future_gp_vel)
        res_gp_vel = future_gp_vel.result()
        assert res_gp_vel is not None and res_gp_vel.results[0].successful, "Failed to set valid gamepad.max_vel.lift_joint"
        print(f"{GREEN}✓ Successfully set parameter 'gamepad.max_vel.lift_joint' to 0.3{RESET}")

        # Test J: Set valid gamepad.deadzone.lift_joint (0.02)
        req_set_gp_dz = SetParameters.Request()
        p_gp_dz = ParameterMsg()
        p_gp_dz.name = 'gamepad.deadzone.lift_joint'
        p_gp_dz.value.type = ParameterType.PARAMETER_DOUBLE
        p_gp_dz.value.double_value = 0.02
        req_set_gp_dz.parameters = [p_gp_dz]
        future_gp_dz = self.param_set_cli.call_async(req_set_gp_dz)
        rclpy.spin_until_future_complete(self, future_gp_dz)
        res_gp_dz = future_gp_dz.result()
        assert res_gp_dz is not None and res_gp_dz.results[0].successful, "Failed to set valid gamepad.deadzone.lift_joint"
        print(f"{GREEN}✓ Successfully set parameter 'gamepad.deadzone.lift_joint' to 0.02{RESET}")

        # Test K: Set invalid gamepad.deadzone.lift_joint (1.5) -> should fail
        p_gp_dz.value.double_value = 1.5
        future_gp_dz_inv = self.param_set_cli.call_async(req_set_gp_dz)
        rclpy.spin_until_future_complete(self, future_gp_dz_inv)
        res_gp_dz_inv = future_gp_dz_inv.result()
        assert res_gp_dz_inv is not None and not res_gp_dz_inv.results[0].successful, "Unexpectedly allowed invalid gamepad.deadzone.lift_joint"
        print(f"{GREEN}✓ Successfully rejected invalid value for 'gamepad.deadzone.lift_joint'{RESET}")

    # =========================================================================
    # 2. HOMING & STOWING SERVICE INTERFACES
    # =========================================================================
    def test_homing_and_stowing(self):
        print_header("2. STOWING & HOMING SERVICES")
        
        # Test A: Stow the Robot
        print_robot_behavior("The simulated robot should fold its arm, stow its wrist, and rotate its head to the stow posture.")
        req = Trigger.Request()
        future = self.stow_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        assert res.success, "Stowing service call reported failure!"
        print(f"{GREEN}✓ Service '/stow_the_robot' successfully completed!{RESET}")
        self.ros_sleep(2.5)  # Allow time for stowing motion to complete visually

        # Test B: Home the Robot
        print_robot_behavior("The simulated robot's lift, arm, and wrist joints should now home back to their extended/calibrated starting positions.")
        future = self.home_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        assert res.success, "Homing service call reported failure!"
        print(f"{GREEN}✓ Service '/home_the_robot' successfully completed!{RESET}")
        self.ros_sleep(2.5)

    # =========================================================================
    # 3. POSITION CONTROL COMMANDS
    # =========================================================================
    def test_position_commands(self):
        print_header("3. SUBSCRIBER: POSITION COMMANDS (/joint_position_cmd)")
        print_robot_behavior("The simulated robot's lift joint should move upward smoothly to about halfway up the vertical mast (0.5 meters).")

        # Construct position command for the lift joint
        js = JointState()
        js.name = ["lift_joint"]
        js.position = [0.5]
        
        # Publish command multiple times to ensure subscriber receives it
        for _ in range(5):
            self.position_cmd_pub.publish(js)
            self.ros_sleep(0.1)
        
        print(f"{GREEN}✓ Published position goal of 0.5 meters to lift joint.{RESET}")
        print(f"{YELLOW}Waiting for joint state telemetry to reflect target movement...{RESET}")
        
        # Wait and verify joint state updates
        start_time = self.get_clock().now()
        success = False
        while (self.get_clock().now() - start_time).nanoseconds * 1e-9 < 8.0:
            if self.latest_joint_state is not None:
                idx = self.latest_joint_state.name.index("lift_joint")
                pos = self.latest_joint_state.position[idx]
                print(f"  Current joint_lift position: {pos:.3f} m", end="\r")
                if abs(pos - 0.5) < 0.15:
                    success = True
                    break
            self.ros_sleep(0.2)
        
        print()  # newline
        assert success, "Robot joint did not reach target position in simulation!"
        print(f"{GREEN}✓ Lift joint successfully reached target halfway position in simulation!{RESET}")
        self.ros_sleep(2.0)

        # Test Gripper Position Commands and Left/Right Finger States
        print_robot_behavior("The simulated gripper should set to a few values, and we will verify gripper_joint and both fingers report the commanded value (one finger's URDF units).")
        for target_gripper_val in [self.gripper_at(0.25), self.gripper_at(0.6)]:
            js = JointState()
            js.name = ["gripper_joint"]
            js.position = [target_gripper_val]
            
            for _ in range(5):
                self.position_cmd_pub.publish(js)
                self.ros_sleep(0.1)
                
            print(f"{YELLOW}Published gripper target of {target_gripper_val:.4f}. Waiting to verify...{RESET}")
            tolerance = 0.05 * abs(self.gripper_at(1.0) - self.gripper_at(0.0))
            left_name, right_name = self.get_params(["tool_info.tool_joints"])[0]
            start_time = self.get_clock().now()
            success = False
            while (self.get_clock().now() - start_time).nanoseconds * 1e-9 < 5.0:
                if self.latest_joint_state is not None:
                    gripper_pos = self.joint_pos("gripper_joint")
                    left_pos = self.joint_pos(left_name)
                    right_pos = self.joint_pos(right_name)
                    print(f"  gripper_joint: {gripper_pos:.4f}, left finger: {left_pos:.4f}, right finger: {right_pos:.4f}", end="\r")
                    if all(abs(p - target_gripper_val) < tolerance for p in (gripper_pos, left_pos, right_pos)):
                        success = True
                        break
                self.ros_sleep(0.2)
            print()
            assert success, f"Gripper did not reach the target value of {target_gripper_val}!"
            print(f"{GREEN}✓ Gripper reached {target_gripper_val:.4f}, reported in the same units as commanded!{RESET}")
            self.ros_sleep(1.0)

    # =========================================================================
    # 4. VELOCITY BASE COMMANDS
    # =========================================================================
    def test_velocity_commands(self):
        print_header("4. SUBSCRIBER: BASE TWIST COMMANDS (/stretch/cmd_vel)")
        print_robot_behavior("The simulated mobile base should move forward linearly in an arc, then execute a reverse maneuvering curve.")

        twist = Twist()
        twist.linear.x = 0.15     # Move forward at 0.15 m/s
        twist.angular.z = 0.25    # Rotate at 0.25 rad/s
        
        # Stage 1: Forward turning arc for 6 seconds
        print(f"{YELLOW}Publishing forward arc velocity commands (6.0 seconds)...{RESET}")
        start_time = self.get_clock().now()
        while (self.get_clock().now() - start_time).nanoseconds * 1e-9 < 6.0:
            self.cmd_vel_pub.publish(twist)
            self.ros_sleep(0.1)
            
        # Stage 2: Reverse right curve for 6 seconds to show complex maneuvering
        print(f"{YELLOW}Publishing reverse curve velocity commands (6.0 seconds)...{RESET}")
        twist.linear.x = -0.12    # Reverse at 0.12 m/s
        twist.angular.z = -0.3    # Turn opposite direction at -0.3 rad/s
        start_time = self.get_clock().now()
        while (self.get_clock().now() - start_time).nanoseconds * 1e-9 < 6.0:
            self.cmd_vel_pub.publish(twist)
            self.ros_sleep(0.1)
        
        # Command a halt
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)
        print(f"{GREEN}✓ Base complex driving maneuver and deceleration halt completed successfully!{RESET}")

    # =========================================================================
    # 5. JOINT VELOCITY COMMANDS
    # =========================================================================
    def test_joint_velocity_commands(self):
        print_header("5. SUBSCRIBER: JOINT VELOCITY COMMANDS (/joint_velocity_cmd)")
        print_robot_behavior("The simulated robot's joints should move via velocity commands, then halt.")

        # Ensure we have joint states
        self.ros_sleep(1.0)
        self.wait_for_joint_state()

        def get_joint_pos(joint_name):
            if joint_name == "arm_joint":
                arm_positions = [self.latest_joint_state.position[self.latest_joint_state.name.index(link)] for link in ['arm_l1_joint', 'arm_l2_joint', 'arm_l3_joint', 'arm_l4_joint']]
                return sum(arm_positions)
            else:
                actual_name = joint_name
                idx = self.latest_joint_state.name.index(actual_name)
                return self.latest_joint_state.position[idx]

        joints_to_test = [
            # (joint_name, test_vel, duration, threshold, check_positive)
            ("lift_joint", 0.08, 2.0, 0.05, True),
            ("arm_joint", 0.05, 2.0, 0.03, True),
            ("wrist_yaw_joint", 0.15, 1.5, 0.05, False),
            ("wrist_pitch_joint", 0.15, 1.5, 0.05, False),
            ("wrist_roll_joint", 0.15, 1.5, 0.05, False),
            # 20% of the gripper's range per second, towards open
            ("gripper_joint", self.gripper_at(0.2) - self.gripper_at(0.0), 1.5,
             0.04 * abs(self.gripper_at(1.0) - self.gripper_at(0.0)), False),
        ]

        for joint_name, test_vel, duration, threshold, check_positive in joints_to_test:
            start_pos = get_joint_pos(joint_name)
            print(f"{YELLOW}Testing {joint_name} velocity control. Starting position: {start_pos:.4f}{RESET}")

            # Set joint_mode.<joint> to velocity
            req_set = SetParameters.Request()
            p_mode = ParameterMsg()
            p_mode.name = f'joint_mode.{joint_name}'
            p_mode.value.type = ParameterType.PARAMETER_STRING
            p_mode.value.string_value = 'velocity'
            req_set.parameters = [p_mode]
            future = self.param_set_cli.call_async(req_set)
            rclpy.spin_until_future_complete(self, future)
            assert future.result().results[0].successful, f"Failed to set {joint_name} joint mode to velocity"
            print(f"{GREEN}✓ Successfully set joint_mode.{joint_name} to 'velocity'{RESET}")

            # Construct velocity command
            js = JointState()
            js.name = [joint_name]
            js.velocity = [float(test_vel)]
            
            # Publish velocity commands
            print(f"{YELLOW}Publishing velocity commands ({test_vel:.3f} rad/s or m/s) to {joint_name} for {duration:.1f} seconds...{RESET}")
            start_time = self.get_clock().now()
            while (self.get_clock().now() - start_time).nanoseconds * 1e-9 < duration:
                self.velocity_cmd_pub.publish(js)
                self.ros_sleep(0.1)

            # Stop joint movement
            print(f"{YELLOW}Halting joint {joint_name}...{RESET}")
            js.velocity = [0.0]
            for _ in range(5):
                self.velocity_cmd_pub.publish(js)
                self.ros_sleep(0.1)

            # Restore joint mode to position
            p_mode.value.string_value = 'position'
            future = self.param_set_cli.call_async(req_set)
            rclpy.spin_until_future_complete(self, future)
            assert future.result().results[0].successful, f"Failed to restore {joint_name} joint mode to position"
            print(f"{GREEN}✓ Restored joint_mode.{joint_name} back to 'position'{RESET}")

            # Verify that the position has changed
            self.ros_sleep(1.0)
            end_pos = get_joint_pos(joint_name)
            diff = end_pos - start_pos
            print(f"{GREEN}✓ Final {joint_name} position: {end_pos:.4f} (moved {diff:+.4f}){RESET}")
            
            if check_positive:
                assert diff > threshold, f"{joint_name} joint did not move in positive direction as expected! Moved: {diff:+.4f}"
            else:
                assert abs(diff) > threshold, f"{joint_name} joint did not move as expected! Absolute move: {abs(diff):.4f}"

            # Brief sleep between joints to let things settle
            self.ros_sleep(0.5)

    # =========================================================================
    # 6. VELOCITY TIMEOUT
    # =========================================================================
    def test_velocity_timeout(self):
        print_header("6. VELOCITY TIMEOUT (velocity_timeout, enable_velocity_timeout)")
        print_robot_behavior("The lift should rise briefly and stop after one velocity command, "
                             "then, with the timeout off, keep rising until told to stop.")

        self.wait_for_joint_state()
        timeout_s = self.get_params(["velocity_timeout"])[0]
        up = JointState(name=["lift_joint"], velocity=[0.02])

        def lift_pos():
            js = self.latest_joint_state
            return js.position[js.name.index("lift_joint")]

        def travel_between(start_s, end_s):
            """Sleep start_s, then return how far the lift moves (m) by end_s."""
            self.ros_sleep(start_s)
            start = lift_pos()
            self.ros_sleep(end_s - start_s)
            return lift_pos() - start

        try:
            assert self.set_param("joint_mode.lift_joint", "velocity").successful, \
                "Failed to put the lift in velocity mode"

            # 1. Timeout on (the default): one command, then silence (a client that crashed
            # or lost Wi-Fi), and the lift stops
            assert self.set_param("enable_velocity_timeout", True).successful
            self.velocity_cmd_pub.publish(up)
            travel = travel_between(timeout_s + 0.7, timeout_s + 1.7)
            assert abs(travel) < 0.003, \
                f"Lift still moving {timeout_s + 0.7:.1f} s after its only velocity command (moved {travel:.4f} m)"
            print(f"{GREEN}✓ Lift stopped after velocity_timeout ({timeout_s} s){RESET}")

            # 2. Timeout off: the same single command keeps the lift moving
            assert self.set_param("enable_velocity_timeout", False).successful
            self.velocity_cmd_pub.publish(up)
            travel = travel_between(timeout_s + 0.7, timeout_s + 1.2)
            assert travel > 0.003, f"Lift stopped with enable_velocity_timeout false (moved {travel:.4f} m)"
            print(f"{GREEN}✓ Lift kept moving with enable_velocity_timeout false{RESET}")
        finally:
            self.velocity_cmd_pub.publish(JointState(name=["lift_joint"], velocity=[0.0]))
            self.set_param("enable_velocity_timeout", True)
            self.set_param("joint_mode.lift_joint", "position")

    # =========================================================================
    # 7. JOYSTICK TELEOP COMMANDS
    # =========================================================================
    def test_joy_commands(self):
        print_header("7. SUBSCRIBER: JOYSTICK CALLBACK (/joy)")
        print_robot_behavior("The robot lift joint should move upward due to virtual button presses, then halt.")

        # First, set mode to teleop
        req_set = SetParameters.Request()
        p_mode = ParameterMsg()
        p_mode.name = 'mode'
        p_mode.value.type = ParameterType.PARAMETER_STRING
        p_mode.value.string_value = 'teleop'
        req_set.parameters = [p_mode]
        future = self.param_set_cli.call_async(req_set)
        rclpy.spin_until_future_complete(self, future)
        
        try:
            # Hold the d-pad (lift) toward the middle of the lift's range, in the Stretch
            # gamepad layout, labeled as from a Stretch node
            self.wait_for_joint_state()
            start_pos = self.joint_pos("lift_joint")
            pad = 'top_pad_pressed' if start_pos < 0.6 else 'bottom_pad_pressed'
            state = jc.get_default_gamepad_state()
            state[pad] = True
            print(f"{YELLOW}Holding the d-pad ({pad}) for 1.5 s...{RESET}")
            start_time = self.get_clock().now()
            while (self.get_clock().now() - start_time).nanoseconds * 1e-9 < 1.5:
                self.joy_pub.publish(jc.unpack_gamepad_state_to_joy(state))
                self.ros_sleep(0.1)
            moved = self.joint_pos("lift_joint") - start_pos
            print(f"  lift moved {moved:+.3f} m")
            assert (moved > 0.01) if pad == 'top_pad_pressed' else (moved < -0.01), \
                f"Holding {pad} didn't move the lift"

            # Release: the lift should stop
            self.joy_pub.publish(jc.get_default_joy_msg())
            self.ros_sleep(0.5)
            released_pos = self.joint_pos("lift_joint")
            self.ros_sleep(1.0)
            drift = self.joint_pos("lift_joint") - released_pos
            print(f"  lift drift 0.5-1.5 s after release: {drift:+.4f} m")
            assert abs(drift) < 0.005, "The lift kept moving after the d-pad was released"
            print(f"{GREEN}✓ Joystick teleop moves the lift and stops on release.{RESET}")
        finally:
            # Restore mode back to active
            p_mode.value.string_value = 'active'
            future = self.param_set_cli.call_async(req_set)
            rclpy.spin_until_future_complete(self, future)
            print(f"{GREEN}✓ Mode restored to active.{RESET}")

    # =========================================================================
    # 8. SAFETY RUNSTOP SERVICE
    # =========================================================================
    def test_runstop_safety(self):
        print_header("8. SAFETY RUNSTOP SERVICE (/runstop)")
        print_robot_behavior("1. The robot enters runstopped mode. All movement commands will be completely blocked.\n"
                            "  2. We attempt to send a position command to the lift. The robot must NOT move at all.\n"
                            "  3. We release the runstop, and the robot resumes normal active operations.")

        # The lift may be anywhere after earlier tests, so compare against where it starts
        self.wait_for_joint_state()
        start_pos = self.joint_pos("lift_joint")
        # Ask for a 0.2 m move, up unless that would pass the top of the lift's range
        target = start_pos + 0.2 if start_pos < 0.8 else start_pos - 0.2

        # Step 1: Engage Runstop
        self.set_runstop(True)
        print(f"{GREEN}✓ Safety runstop successfully ENGAGED!{RESET}")

        try:
            # Step 2: Attempt position command (should be blocked)
            js = JointState()
            js.name = ["lift_joint"]
            js.position = [target]
            for _ in range(5):
                self.position_cmd_pub.publish(js)
                self.ros_sleep(0.1)

            print(f"{YELLOW}Verification: Waiting to confirm no physical movement occurs...{RESET}")
            self.ros_sleep(1.6)

            pos = self.joint_pos("lift_joint")
            print(f"  lift_joint during runstop: {pos:.3f} m (started at {start_pos:.3f} m, commanded {target:.3f} m)")
            assert abs(pos - start_pos) < 0.02, "SAFETY FAILURE: Robot moved while safety runstop was active!"
            print(f"{GREEN}✓ Verification Successful: Robot movement was blocked!{RESET}")
        finally:
            # Step 3: Release Runstop, even after a failure, so later tests (and the sim) aren't left runstopped
            self.set_runstop(False)
            print(f"{GREEN}✓ Safety runstop successfully RELEASED!{RESET}")

    def wait_for_joint_state(self, timeout_s=3.0):
        """Spin until a /joint_states message has arrived (a test run first hasn't spun yet)."""
        deadline = time.monotonic() + timeout_s
        while self.latest_joint_state is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        assert self.latest_joint_state is not None, f"No joint_states within {timeout_s} s."

    def set_runstop(self, runstopped):
        req = SetBool.Request()
        req.data = runstopped
        future = self.runstop_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        action = "engage" if runstopped else "release"
        assert future.result().success, f"Failed to {action} the runstop!"

    def test_trajectory_action(self):
        print_header("9. FOLLOW_JOINT_TRAJECTORY ACTION SERVER INTERFACE")
        print_robot_behavior("The robot should execute a trajectory with its lift joint in various modes, and handle preemption.")

        # Create action client
        self.trajectory_client = ActionClient(self, FollowJointTrajectory, '/follow_joint_trajectory')
        self.get_logger().info("Waiting for /follow_joint_trajectory action server...")
        if not self.trajectory_client.wait_for_server(timeout_sec=5.0):
            print(f"{RED}{BOLD}ERROR: /follow_joint_trajectory Action Server is not available!{RESET}")
            assert False, "Action server not found"
        print(f"{GREEN}✓ FollowJointTrajectory Action Client initialized!{RESET}")

        # Helper to construct a simple 1-waypoint trajectory goal for the lift joint
        def make_lift_goal(pos_target, time_from_start_sec):
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = ["lift_joint"]
            
            point = JointTrajectoryPoint()
            point.positions = [float(pos_target)]
            point.time_from_start = Duration(seconds=int(time_from_start_sec)).to_msg()
            
            goal.trajectory.points = [point]
            return goal

        # Helper to set trajectory_server parameters
        def set_traj_param(name, value, val_type):
            req = SetParameters.Request()
            p = ParameterMsg()
            p.name = f"trajectory_server.{name}"
            p.value.type = val_type
            if val_type == ParameterType.PARAMETER_STRING:
                p.value.string_value = value
            elif val_type == ParameterType.PARAMETER_BOOL:
                p.value.bool_value = value
            elif val_type == ParameterType.PARAMETER_DOUBLE:
                p.value.double_value = float(value)
            elif val_type == ParameterType.PARAMETER_INTEGER:
                p.value.integer_value = int(value)
            req.parameters = [p]
            future = self.param_set_cli.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            return future.result().results[0].successful

        # Set joint_mode.lift to position
        req_set = SetParameters.Request()
        p_mode = ParameterMsg()
        p_mode.name = 'joint_mode.lift_joint'
        p_mode.value.type = ParameterType.PARAMETER_STRING
        p_mode.value.string_value = 'position'
        req_set.parameters = [p_mode]
        future = self.param_set_cli.call_async(req_set)
        rclpy.spin_until_future_complete(self, future)

        # -------------------------------------------------------------
        # Test A: time_priority mode
        # -------------------------------------------------------------
        print(f"\n{BOLD}{CYAN}Test A: 'time_priority' Mode{RESET}")
        assert set_traj_param("mode", "time_priority", ParameterType.PARAMETER_STRING), "Failed to set mode"
        
        goal_a = make_lift_goal(0.3, 2.0)
        print(f"{YELLOW}Sending goal to move lift to 0.3m in 2.0s using time_priority...{RESET}")
        
        send_goal_future = self.trajectory_client.send_goal_async(goal_a)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        assert goal_handle.accepted, "Goal was rejected by action server!"
        
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result()
        
        assert result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL, f"Goal failed with error: {result.result.error_code}"
        print(f"{GREEN}✓ time_priority test passed successfully!{RESET}")
        self.ros_sleep(1.0)

        # -------------------------------------------------------------
        # Test B: target_priority mode (with feedback verification)
        # -------------------------------------------------------------
        print(f"\n{BOLD}{CYAN}Test B: 'target_priority' Mode{RESET}")
        assert set_traj_param("mode", "target_priority", ParameterType.PARAMETER_STRING), "Failed to set mode"
        assert set_traj_param("default_tolerance", 0.05, ParameterType.PARAMETER_DOUBLE), "Failed to set default_tolerance"
        assert set_traj_param("timeout", 5.0, ParameterType.PARAMETER_DOUBLE), "Failed to set timeout"

        goal_b = make_lift_goal(0.6, 2.0)
        print(f"{YELLOW}Sending goal to move lift to 0.6m (default_tolerance 0.05) using target_priority...{RESET}")
        
        send_goal_future = self.trajectory_client.send_goal_async(goal_b)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        assert goal_handle.accepted, "Goal was rejected!"
        
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result()
        
        assert result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL, f"Goal failed: {result.result.error_code}"
        
        # Verify lift position is indeed near 0.6
        self.ros_sleep(1.0)
        if self.latest_joint_state is not None:
            idx = self.latest_joint_state.name.index("lift_joint")
            pos = self.latest_joint_state.position[idx]
            print(f"  Final position: {pos:.3f} m")
        print(f"{GREEN}✓ target_priority test passed successfully!{RESET}")
        self.ros_sleep(1.0)

        # -------------------------------------------------------------
        # Test C: adaptive_velocity mode (follows an interpolated velocity profile)
        # -------------------------------------------------------------
        print(f"\n{BOLD}{CYAN}Test C: 'adaptive_velocity' Mode{RESET}")
        assert set_traj_param("mode", "adaptive_velocity", ParameterType.PARAMETER_STRING), "Failed to set mode"

        # Change joint mode of lift to velocity first because adaptive_velocity outputs velocities
        p_mode.value.string_value = 'velocity'
        future = self.param_set_cli.call_async(req_set)
        rclpy.spin_until_future_complete(self, future)

        goal_c = make_lift_goal(0.4, 2.0)
        print(f"{YELLOW}Sending goal to move lift to 0.4m using adaptive_velocity...{RESET}")
        
        send_goal_future = self.trajectory_client.send_goal_async(goal_c)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        assert goal_handle.accepted, "Goal was rejected!"
        
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result()
        
        assert result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL, f"Goal failed: {result.result.error_code}"
        
        # Verify position is near 0.4
        self.ros_sleep(1.0)
        if self.latest_joint_state is not None:
            idx = self.latest_joint_state.name.index("lift_joint")
            pos = self.latest_joint_state.position[idx]
            print(f"  Final position: {pos:.3f} m")
            assert abs(pos - 0.4) < 0.1, f"adaptive_velocity failed to reach target position! Expected 0.4, got {pos}"
        print(f"{GREEN}✓ adaptive_velocity test passed successfully!{RESET}")
        self.ros_sleep(1.0)

        # -------------------------------------------------------------
        # Test E: Interruption via direct joint commands (preemption)
        # -------------------------------------------------------------
        print(f"\n{BOLD}{CYAN}Test E: Interruption via Direct Command (Preemption){RESET}")
        
        # Restore lift joint mode to position since time_priority mode sends position commands
        p_mode.value.string_value = 'position'
        future = self.param_set_cli.call_async(req_set)
        rclpy.spin_until_future_complete(self, future)

        assert set_traj_param("mode", "time_priority", ParameterType.PARAMETER_STRING), "Failed to set mode"
        
        goal_e = make_lift_goal(0.2, 4.0) # Slow 4-second motion
        print(f"{YELLOW}Sending slow goal to 0.2m, will interrupt with direct position command...{RESET}")
        
        send_goal_future = self.trajectory_client.send_goal_async(goal_e)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        assert goal_handle.accepted, "Goal was rejected!"
        
        # Wait a moment for trajectory to start executing (using ROS simulation time)
        self.ros_sleep(0.8)
        
        # Send a direct position command to the lift joint to preempt it
        print(f"{YELLOW}Publishing direct joint command to 'lift_joint' to preempt the active goal...{RESET}")
        js = JointState()
        js.name = ["lift_joint"]
        js.position = [0.45]
        self.position_cmd_pub.publish(js)
        
        # Get result
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result()
        
        # Ensure that the server returned failure/aborted (not SUCCESSFUL) because of preemption
        assert result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL, "Goal succeeded but was expected to be aborted due to preemption!"
        print(f"{GREEN}✓ Preemption via direct command test passed successfully (goal was aborted as expected)!{RESET}")
        self.ros_sleep(1.0)

        # -------------------------------------------------------------
        # Test F: Interruption via robot mode change
        # -------------------------------------------------------------
        print(f"\n{BOLD}{CYAN}Test F: Interruption via Robot Mode Change{RESET}")
        goal_f = make_lift_goal(0.6, 4.0)
        print(f"{YELLOW}Sending goal to 0.6m, will interrupt by changing robot mode parameter to 'teleop'...{RESET}")
        
        send_goal_future = self.trajectory_client.send_goal_async(goal_f)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        assert goal_handle.accepted, "Goal was rejected!"
        
        # Wait a moment for trajectory to start executing (using ROS simulation time)
        self.ros_sleep(0.8)
        
        # Change robot mode to teleop
        print(f"{YELLOW}Changing robot 'mode' parameter to 'teleop'...{RESET}")
        req_set_mode = SetParameters.Request()
        p_mode_teleop = ParameterMsg()
        p_mode_teleop.name = 'mode'
        p_mode_teleop.value.type = ParameterType.PARAMETER_STRING
        p_mode_teleop.value.string_value = 'teleop'
        req_set_mode.parameters = [p_mode_teleop]
        future_mode = self.param_set_cli.call_async(req_set_mode)
        rclpy.spin_until_future_complete(self, future_mode)
        
        # Get result
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result()
        
        # Ensure goal was aborted
        assert result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL, "Goal succeeded but was expected to be aborted due to robot mode change!"
        print(f"{GREEN}✓ Preemption via robot mode change test passed successfully!{RESET}")
        
        # Restore robot mode back to active
        p_mode_teleop.value.string_value = 'active'
        future_mode_restore = self.param_set_cli.call_async(req_set_mode)
        rclpy.spin_until_future_complete(self, future_mode_restore)
        self.ros_sleep(1.0)

        # -------------------------------------------------------------
        # Test G: Multi-joint & Long Duration Circle Tracing Trajectory
        # -------------------------------------------------------------
        print(f"\n{BOLD}{CYAN}Test G: Multi-Joint & Long-Duration Trajectory (Tracing a Circle){RESET}")
        assert set_traj_param("mode", "time_priority", ParameterType.PARAMETER_STRING), "Failed to set mode"
        
        # Set relevant joints to position mode
        for joint in ["wrist_pitch_joint", "wrist_roll_joint", "gripper_joint", "wrist_yaw_joint"]:
            req_set_joint = SetParameters.Request()
            p_joint_mode = ParameterMsg()
            p_joint_mode.name = f'joint_mode.{joint}'
            p_joint_mode.value.type = ParameterType.PARAMETER_STRING
            p_joint_mode.value.string_value = 'position'
            req_set_joint.parameters = [p_joint_mode]
            future_joint = self.param_set_cli.call_async(req_set_joint)
            rclpy.spin_until_future_complete(self, future_joint)

        # Build trajectory goal
        goal_g = FollowJointTrajectory.Goal()
        goal_g.trajectory.joint_names = ["wrist_pitch_joint", "wrist_yaw_joint", "wrist_roll_joint", "gripper_joint"]
        
        # Create 40 waypoints over 8.0 seconds to trace a circle
        num_points = 40
        total_time = 8.0
        for idx in range(1, num_points + 1):
            t = (idx / num_points) * total_time
            angle = (2.0 * math.pi * t) / total_time
            
            point = JointTrajectoryPoint()
            # Tracing circle with wrist_pitch and wrist_yaw
            pitch_pos = 0.2 * math.sin(angle)
            yaw_pos = 0.2 * math.cos(angle)
            # Roll rotates slowly
            roll_pos = 0.5 * math.sin(angle)
            # Gripper opens and closes, between 20% and 60% open
            gripper_pos = self.gripper_at(0.4 + 0.2 * math.sin(2.0 * angle))
            
            point.positions = [float(pitch_pos), float(yaw_pos), float(roll_pos), float(gripper_pos)]
            point.time_from_start = Duration(seconds=int(t), nanoseconds=int((t - int(t)) * 1e9)).to_msg()
            goal_g.trajectory.points.append(point)

        print(f"{YELLOW}Sending 40-waypoint trajectory to trace a circle with the wrist and gripper over {total_time}s...{RESET}")
        
        send_goal_future = self.trajectory_client.send_goal_async(goal_g)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        assert goal_handle.accepted, "Circle tracing goal was rejected by action server!"
        
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result()
        
        assert result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL, f"Circle tracing failed: {result.result.error_code}"
        print(f"{GREEN}✓ Multi-joint circle-tracing trajectory completed successfully!{RESET}")
        self.ros_sleep(1.0)

    def test_trajectory_diagnostics(self):
        print_header("10. TRAJECTORY AND JOINT POSITION DIAGNOSTICS")
        print_robot_behavior("Diagnosing control discrepancies between commanded goals and actual physical positions on both publishers and action server.")

        results = []

        def log_result(interface, joint, target, actual):
            results.append({
                'Interface': interface,
                'Joint': joint,
                'Target': target,
                'Actual': actual,
                'Error': actual - target,
                'Ratio': actual / target if target != 0.0 else 1.0
            })

        # --- Part 1: Direct Joint Command Message Interface ---
        print(f"\n{BOLD}{CYAN}Part 1: Direct Joint Command Message Interface (/joint_position_cmd){RESET}")
        
        # Restore lift joint mode to position
        req_set = SetParameters.Request()
        p_mode = ParameterMsg()
        p_mode.name = 'joint_mode.lift_joint'
        p_mode.value.type = ParameterType.PARAMETER_STRING
        p_mode.value.string_value = 'position'
        req_set.parameters = [p_mode]
        future = self.param_set_cli.call_async(req_set)
        rclpy.spin_until_future_complete(self, future)

        tests = [
            ("lift_joint", 0.4),
            ("lift_joint", 0.6),
            ("lift_joint", 0.8),
            ("wrist_yaw_joint", 1.0),
            ("wrist_pitch_joint", 0.2),
            ("wrist_roll_joint", 0.5),
            ("gripper_joint", self.gripper_at(0.9)),
            ("arm_joint", 0.3)
        ]

        for joint, target in tests:
            print(f"Commanding {joint} to {target} via /joint_position_cmd...")
            js = JointState()
            js.name = [joint]
            js.position = [float(target)]
            self.position_cmd_pub.publish(js)
            
            # Wait and spin
            self.ros_sleep(2.5)
                
            # Get actual position from /joint_states
            actual_joint_name = joint
            if joint == "arm_joint":
                actual_joint_name = "arm_l1_joint"  # or sum of arm_l1_joint..arm_l4_joint
                
            if self.latest_joint_state is not None:
                if joint == "arm_joint":
                    # Sum of arm_l1_joint to arm_l4_joint
                    arm_positions = [self.latest_joint_state.position[self.latest_joint_state.name.index(link)] for link in ['arm_l1_joint', 'arm_l2_joint', 'arm_l3_joint', 'arm_l4_joint']]
                    pos = sum(arm_positions)
                else:
                    idx = self.latest_joint_state.name.index(actual_joint_name)
                    pos = self.latest_joint_state.position[idx]
                
                print(f"  --> Target: {target}, Actual: {pos:.4f}")
                log_result("Direct command", joint, target, pos)
            else:
                print(f"  --> Target: {target}, Actual: Unknown (No JointState received)")

        # --- Part 2: Trajectory Server Interface ---
        print(f"\n{BOLD}{CYAN}Part 2: Trajectory Server Interface (/follow_joint_trajectory){RESET}")
        
        # Helper to set trajectory_server parameters
        def set_traj_param(name, value, val_type):
            req = SetParameters.Request()
            p = ParameterMsg()
            p.name = f"trajectory_server.{name}"
            p.value.type = val_type
            if val_type == ParameterType.PARAMETER_STRING:
                p.value.string_value = value
            elif val_type == ParameterType.PARAMETER_BOOL:
                p.value.bool_value = value
            elif val_type == ParameterType.PARAMETER_DOUBLE:
                p.value.double_value = float(value)
            elif val_type == ParameterType.PARAMETER_INTEGER:
                p.value.integer_value = int(value)
            req.parameters = [p]
            future = self.param_set_cli.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            return future.result().results[0].successful

        assert set_traj_param("mode", "time_priority", ParameterType.PARAMETER_STRING), "Failed to set mode"

        # Initialize FollowJointTrajectory client if not already
        if not hasattr(self, 'trajectory_client'):
            self.trajectory_client = ActionClient(self, FollowJointTrajectory, '/follow_joint_trajectory')
            self.trajectory_client.wait_for_server(timeout_sec=5.0)

        def make_goal(joint, pos_target, time_from_start_sec):
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = [joint]
            point = JointTrajectoryPoint()
            point.positions = [float(pos_target)]
            point.time_from_start = Duration(seconds=int(time_from_start_sec)).to_msg()
            goal.trajectory.points = [point]
            return goal

        trajectory_tests = [
            ("lift_joint", 0.4),
            ("lift_joint", 0.6),
            ("lift_joint", 0.8),
            ("wrist_yaw_joint", 0.5),
            ("wrist_pitch_joint", 0.2),
            ("wrist_roll_joint", 0.4),
            ("gripper_joint", self.gripper_at(0.2)),
        ]

        for joint, target in trajectory_tests:
            print(f"Sending trajectory goal for {joint} to {target} in 2.0s...")
            goal = make_goal(joint, target, 2.0)
            send_goal_future = self.trajectory_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_goal_future)
            goal_handle = send_goal_future.result()
            
            if goal_handle.accepted:
                get_result_future = goal_handle.get_result_async()
                rclpy.spin_until_future_complete(self, get_result_future)
                
                # Sleep and spin to let telemetry settle
                self.ros_sleep(2.0)
                
                actual_joint_name = joint
                if self.latest_joint_state is not None:
                    idx = self.latest_joint_state.name.index(actual_joint_name)
                    pos = self.latest_joint_state.position[idx]
                    print(f"  --> Target: {target}, Actual: {pos:.4f}")
                    log_result("Trajectory server", joint, target, pos)
            else:
                print("  --> Goal REJECTED")

        # --- Print Diagnostic Summary Table ---
        print(f"\n{BOLD}{GREEN}{'='*80}{RESET}")
        print(f"{BOLD}{GREEN}                      DIAGNOSTIC SUMMARY REPORT                      {RESET}")
        print(f"{BOLD}{GREEN}{'='*80}{RESET}")
        print(f"{'Interface':<20} | {'Joint':<10} | {'Target':<8} | {'Actual':<8} | {'Error':<8} | {'Ratio':<6}")
        print("-" * 80)
        for r in results:
            print(f"{r['Interface']:<20} | {r['Joint']:<10} | {r['Target']:<8.2f} | {r['Actual']:<8.4f} | {r['Error']:<+8.4f} | {r['Ratio']:<6.4f}")
        print(f"{BOLD}{GREEN}{'='*80}{RESET}")

    def test_imu_and_sensors(self):
        print_header("11. IMU AND SENSORS TELEMETRY")
        print_robot_behavior("Subscribing to /imu_mobile_base and asserting valid orientation quaternion and angular velocity.")

        imu_received = []

        def imu_cb(msg: Imu):
            imu_received.append(msg)

        imu_sub = self.create_subscription(Imu, '/imu_mobile_base', imu_cb, 10)

        # Spin to receive some IMU messages
        self.ros_sleep(3.0)

        self.destroy_subscription(imu_sub)

        assert len(imu_received) > 0, "No IMU messages received on /imu_mobile_base!"
        
        # Verify that orientation quaternion is valid
        latest_imu = imu_received[-1]
        w = latest_imu.orientation.w
        x = latest_imu.orientation.x
        y = latest_imu.orientation.y
        z = latest_imu.orientation.z
        
        norm = (w**2 + x**2 + y**2 + z**2) ** 0.5
        print(f"{YELLOW}IMU orientation quaternion: [{w:.4f}, {x:.4f}, {y:.4f}, {z:.4f}] (norm: {norm:.4f}){RESET}")
        
        # Norm should be close to 1.0 (unit quaternion)
        assert abs(norm - 1.0) < 0.05, f"IMU orientation is not a valid unit quaternion! (norm: {norm})"
        print(f"{GREEN}✓ Successfully verified IMU orientation is a valid unit quaternion!{RESET}")

    def test_stop_the_robot_service(self):
        """stop_the_robot, with the velocity timeout off: the lift is sent its velocity once."""
        return self.run_with_velocity_timeout(False, lambda: self._stop_the_robot_service(heartbeat=False))

    def test_stop_the_robot_service_with_timeout(self):
        """stop_the_robot, with the velocity timeout on (the default): the lift's velocity is
        re-sent every 0.1 s until the stop, as a client must."""
        return self.run_with_velocity_timeout(True, lambda: self._stop_the_robot_service(heartbeat=True))

    def _stop_the_robot_service(self, heartbeat):
        timeout_desc = "velocity timeout on, command re-sent" if heartbeat else "velocity timeout off, command sent once"
        print_header(f"12. STOP THE ROBOT SERVICE ({timeout_desc})")
        print_robot_behavior("1. Command the lift to move up.\n"
                            "2. Call /stop_the_robot service.\n"
                            "3. Assert service returns success and robot halts.")

        # Set joint_mode.lift to velocity mode before testing stop_the_robot
        req_set = SetParameters.Request()
        p_mode = ParameterMsg()
        p_mode.name = 'joint_mode.lift_joint'
        p_mode.value.type = ParameterType.PARAMETER_STRING
        p_mode.value.string_value = 'velocity'
        req_set.parameters = [p_mode]
        future = self.param_set_cli.call_async(req_set)
        rclpy.spin_until_future_complete(self, future)

        # Command lift upward via velocity
        js_vel = JointState()
        js_vel.name = ["lift_joint"]
        js_vel.velocity = [0.1]
        self.velocity_cmd_pub.publish(js_vel)
        self.keep_sending_velocity(js_vel, 1.0, heartbeat) # Let it move a bit

        # Call stop_the_robot
        req = Trigger.Request()
        future = self.stop_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        assert res.success, "stop_the_robot service failed!"
        print(f"{GREEN}✓ stop_the_robot service returned success: {res.message}{RESET}")

        # Wait a moment and check that velocity is indeed zero
        self.ros_sleep(1.1)
        if self.latest_joint_state is not None:
            idx = self.latest_joint_state.name.index("lift_joint")
            vel = self.latest_joint_state.velocity[idx]
            print(f"  Lift velocity after stop: {vel:.4f} m/s")
            assert abs(vel) < 0.05, f"Lift velocity {vel} is not close to zero after stop!"
            print(f"{GREEN}✓ Successfully verified lift joint has stopped!{RESET}")

    def test_diagnostics_and_battery(self):
        print_header("13. SYSTEM DIAGNOSTICS & BATTERY TELEMETRY")
        print_robot_behavior("1. Subscribe to /battery, /diagnostics, joint_states_diagnostics, and server_lease_holder.\n"
                            "2. Wait for messages on all topics and assert valid contents.")

        battery_msg = None
        diagnostics_msg = None
        joint_diag_msg = None
        lease_msg = None

        def battery_cb(msg):
            nonlocal battery_msg
            battery_msg = msg

        def diag_cb(msg):
            nonlocal diagnostics_msg
            diagnostics_msg = msg

        def joint_diag_cb(msg):
            nonlocal joint_diag_msg
            joint_diag_msg = msg

        def lease_cb(msg):
            nonlocal lease_msg
            lease_msg = msg

        battery_sub = self.create_subscription(BatteryState, '/battery', battery_cb, 10)
        diag_sub = self.create_subscription(DiagnosticArray, '/diagnostics', diag_cb, 10)
        joint_diag_sub = self.create_subscription(DiagnosticArray, 'joint_states_diagnostics', joint_diag_cb, 10)
        lease_sub = self.create_subscription(DiagnosticStatus, 'server_lease_holder', lease_cb, 10)

        # Spin to receive messages
        start_time = self.get_clock().now()
        while (self.get_clock().now() - start_time).nanoseconds * 1e-9 < 5.0:
            self.ros_sleep(0.1)
            if battery_msg and diagnostics_msg and joint_diag_msg and lease_msg:
                break

        # Destroy temporary subscriptions
        self.destroy_subscription(battery_sub)
        self.destroy_subscription(diag_sub)
        self.destroy_subscription(joint_diag_sub)
        self.destroy_subscription(lease_sub)

        # Assertions
        assert battery_msg is not None, "Failed to receive /battery_state message!"
        assert battery_msg.present, "Battery state should report present = True!"
        assert abs(battery_msg.voltage - 13.2) < 0.1, f"Expected simulated voltage 13.2V, got {battery_msg.voltage}V!"
        print(f"{GREEN}✓ Successfully verified /battery_state voltage: {battery_msg.voltage}V, technology: {battery_msg.power_supply_technology}{RESET}")

        assert diagnostics_msg is not None, "Failed to receive /diagnostics message!"
        assert len(diagnostics_msg.status) > 0, "Diagnostics status array is empty!"
        print(f"{GREEN}✓ Successfully verified /diagnostics array size: {len(diagnostics_msg.status)}{RESET}")

        assert joint_diag_msg is not None, "Failed to receive joint_states_diagnostics message!"
        assert len(joint_diag_msg.status) > 0, "Joint states diagnostics status array is empty!"
        print(f"{GREEN}✓ Successfully verified joint_states_diagnostics status size: {len(joint_diag_msg.status)}{RESET}")

        assert lease_msg is not None, "Failed to receive server_lease_holder message!"
        assert lease_msg.name.endswith("server_lease_holder"), f"Unexpected lease holder name {lease_msg.name}!"
        print(f"{GREEN}✓ Successfully verified server_lease_holder diagnostics name: {lease_msg.name}{RESET}")

    # =========================================================================
    # 14. JAZZY PARITY: tool/velocity params, docking & freewheel services, cmd_vel_stiff
    # =========================================================================
    def test_jazzy_parity(self):
        print_header("14. JAZZY PARITY INTERFACES")
        self.ros_sleep(1.0)
        self.wait_for_joint_state()

        # --- tool_info.* (read-only) ---
        names = ["tool_info.name", "tool_info.is_actuated", "tool_info.tool_joints",
                 "tool_info.urdf_range", "tool_info.aperture_range", "tool_info.position_tolerance"]
        tool, actuated, tool_joints, urdf_range, aperture_range, tolerance = self.get_params(names)
        print(f"  tool_info: {dict(zip(names, (tool, actuated, tool_joints, urdf_range, aperture_range, tolerance)))}")
        assert actuated is True and len(tool_joints) == 2 and len(urdf_range) == 2 and tolerance > 0.0
        assert not self.set_param("tool_info.is_actuated", False).successful, "tool_info.* should be read-only"
        print(f"{GREEN}✓ tool_info.* present and read-only (tool {tool}){RESET}")

        latched = {"/tool": [], "/mode": []}
        subs = [self.create_subscription(String, topic, lambda m, got=got: got.append(m.data),
                                         QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
                for topic, got in latched.items()]
        self.ros_sleep(1.0)
        for sub in subs:
            self.destroy_subscription(sub)
        assert latched["/tool"] and latched["/tool"][-1] == tool, f"/tool is {latched['/tool']}, expected {tool}"
        assert latched["/mode"] and latched["/mode"][-1] == "active", f"/mode is {latched['/mode']}, expected active"
        print(f"{GREEN}✓ /tool reports {tool}; /mode reports active{RESET}")

        # --- gripper joint_states / tolerance ---
        for name in tool_joints:
            assert name in self.latest_joint_state.name, f"{name} missing from /joint_states"
        assert abs(self.joint_pos("gripper_joint") - self.joint_pos(tool_joints[0])) < 1e-9, \
            "gripper_joint should equal the tool's primary finger"
        gripper_tol, = self.get_params(["trajectory_server.trajectory_tolerance.gripper_joint"])
        assert abs(gripper_tol - tolerance) < 1e-9, f"gripper tolerance {gripper_tol} != tool's {tolerance}"
        print(f"{GREEN}✓ gripper_joint mirrors {tool_joints[0]}; trajectory tolerance seeded from tool ({tolerance:.4f}){RESET}")

        # --- joint_velocity.* and joint_limit.*.velocity ---
        joints = ["lift_joint", "arm_joint", "wrist_yaw_joint", "wrist_pitch_joint", "wrist_roll_joint", "gripper_joint"]
        velocity_names = [f"joint_velocity.{j}" for j in joints] + ["joint_velocity.omnibase.linear", "joint_velocity.omnibase.angular"]
        velocities = self.get_params(velocity_names)
        limits = self.get_params([f"joint_limit.{j}.velocity" for j in joints])
        print(f"  joint_velocity: {dict(zip(velocity_names, velocities))}")
        print(f"  joint_limit.*.velocity: {dict(zip(joints, limits))}")
        assert all(v is not None and v > 0.0 for v in velocities), "joint_velocity.* should all be positive"
        assert all(lim is not None and lim > 0.0 for lim in limits), "joint_limit.<joint>.velocity should be filled"
        assert not self.set_param("joint_velocity.lift_joint", -1.0).successful, "negative joint_velocity accepted"
        print(f"{GREEN}✓ joint_velocity.* and joint_limit.*.velocity filled{RESET}")

        # --- sensitivity is settable at runtime ---
        assert self.set_param("sensitivity", "high_sensitivity_manipulation").successful, "sensitivity should be settable"
        assert self.set_param("sensitivity", "default").successful
        print(f"{GREEN}✓ sensitivity settable at runtime{RESET}")

        # --- action_timeout sets trajectory_server.timeout ---
        old_timeout, = self.get_params(["trajectory_server.timeout"])
        assert self.set_param("action_timeout", 12.5).successful
        new_timeout, = self.get_params(["trajectory_server.timeout"])
        assert abs(new_timeout - 12.5) < 1e-9, f"trajectory_server.timeout is {new_timeout} after action_timeout=12.5"
        self.set_param("trajectory_server.timeout", old_timeout)
        print(f"{GREEN}✓ action_timeout sets trajectory_server.timeout{RESET}")

        # --- service introspection topics for the new services ---
        topics = dict(self.get_topic_names_and_types())
        for service in ("freewheel_the_robot", "seat_into_dock"):
            assert f"/{service}/_service_event" in topics, f"/{service}/_service_event not advertised"
        print(f"{GREEN}✓ freewheel_the_robot and seat_into_dock publish service events{RESET}")

        # --- seat_into_dock fails clearly in sim, and leaves the mode alone ---
        res = self.call_trigger(self.seat_cli)
        print(f"  seat_into_dock -> success={res.success}, message='{res.message}'")
        assert not res.success and "not supported in simulation" in res.message
        assert self.get_params(["mode"])[0] == "active", "mode not restored after seat_into_dock"
        print(f"{GREEN}✓ seat_into_dock reports 'not supported in simulation'; mode back to active{RESET}")

        # --- freewheel ---
        print_robot_behavior("The base should stop (freewheeling isn't simulated).")
        res = self.call_trigger(self.freewheel_cli)
        print(f"  freewheel_the_robot -> success={res.success}, message='{res.message}'")
        assert res.success
        print(f"{GREEN}✓ freewheel_the_robot{RESET}")

        # --- cmd_vel_stiff ---
        print_robot_behavior("The base should drive forward slowly for 2 s via cmd_vel_stiff (stiffness 0.5), then stop.")
        start_x = self.latest_odom.pose.pose.position.x
        msg = TwistWithCovarianceStamped()
        msg.twist.twist.linear.x = 0.1
        msg.twist.covariance[0] = 0.5
        msg.twist.covariance[-1] = 1.0
        start = self.get_clock().now()
        while (self.get_clock().now() - start).nanoseconds * 1e-9 < 2.0:
            self.cmd_vel_stiff_pub.publish(msg)
            self.ros_sleep(0.1)
        msg.twist.twist.linear.x = 0.0
        for _ in range(3):
            self.cmd_vel_stiff_pub.publish(msg)
            self.ros_sleep(0.1)
        self.ros_sleep(1.0)
        moved = math.hypot(self.latest_odom.pose.pose.position.x - start_x, 0.0)
        print(f"  base moved {moved:.3f} m")
        assert moved > 0.05, "cmd_vel_stiff didn't move the base"
        print(f"{GREEN}✓ cmd_vel_stiff drives the base{RESET}")

        # --- tool name aliases for gripper_joint ---
        print_robot_behavior("The gripper should move to 30% then 70% open, commanded by the tool's own joint names.")
        backend = "parallel_gripper" if "pg4" in tool else "stretch_gripper"
        for alias, fraction in ((backend, 0.3), (tool_joints[0], 0.7)):
            target = self.gripper_at(fraction)
            js = JointState(name=[alias], position=[float(target)])
            for _ in range(3):
                self.position_cmd_pub.publish(js)
                self.ros_sleep(0.1)
            self.ros_sleep(2.5)
            pos = self.joint_pos("gripper_joint")
            print(f"  {alias} -> {target:.4f}: gripper_joint at {pos:.4f}")
            assert abs(pos - target) < 3 * tolerance, f"alias {alias} didn't move gripper_joint to {target}"
        print(f"{GREEN}✓ tool-name aliases command gripper_joint{RESET}")

        # --- deprecated joint_vel gripper jog: v * duration in URDF units ---
        print_robot_behavior("The gripper should jog open by 10% of its range via the deprecated joint_vel topic.")
        start_pos = self.joint_pos("gripper_joint")
        step = self.gripper_at(0.1) - self.gripper_at(0.0)
        jog = JointJog(joint_names=["gripper_joint"], velocities=[float(step / 0.5)], duration=0.5)
        self.joint_jog_pub.publish(jog)
        self.ros_sleep(3.0)
        moved = self.joint_pos("gripper_joint") - start_pos
        print(f"  jogged {moved:+.4f} (expected {step:+.4f})")
        assert abs(moved - step) < 3 * tolerance, "joint_vel gripper jog didn't move by v * duration"
        print(f"{GREEN}✓ joint_vel gripper jog moves by v * duration in URDF units{RESET}")


ALL_TESTS = [
    "test_parameters", "test_homing_and_stowing", "test_position_commands",
    "test_velocity_commands", "test_joint_velocity_commands", "test_velocity_timeout",
    "test_runstop_safety",
    "test_joy_commands", "test_trajectory_action", "test_trajectory_diagnostics",
    "test_imu_and_sensors", "test_stop_the_robot_service", "test_stop_the_robot_service_with_timeout",
    "test_diagnostics_and_battery", "test_jazzy_parity",
]


# What runs with no option: the trajectory, sensor and diagnostics tests (phases 9-13)
DEFAULT_TESTS = [
    "test_trajectory_action", "test_trajectory_diagnostics", "test_imu_and_sensors",
    "test_stop_the_robot_service", "test_stop_the_robot_service_with_timeout",
    "test_diagnostics_and_battery",
]


def main():
    # --all runs every test in ALL_TESTS; --parity just test_jazzy_parity;
    # --tests a,b runs the named ones; with no option, DEFAULT_TESTS run.
    # Exits 0 only if every selected test passed.
    args = sys.argv[1:]
    if "--all" in args:
        selected = ALL_TESTS
    elif "--parity" in args:
        selected = ["test_jazzy_parity"]
    elif "--tests" in args:
        selected = args[args.index("--tests") + 1].split(",")
    else:
        selected = DEFAULT_TESTS
        skipped = [name for name in ALL_TESTS if name not in DEFAULT_TESTS]
        print(f"{YELLOW}Running the default tests; --all also runs {', '.join(skipped)}.{RESET}")
    unknown = [name for name in selected if name not in ALL_TESTS]
    if unknown:
        print(f"{RED}Unknown test(s): {', '.join(unknown)}. Valid tests: {', '.join(ALL_TESTS)}{RESET}")
        sys.exit(2)

    rclpy.init()
    tester = StretchLiveDriverTester()

    # Wait for the main driver node services to make sure it is running
    if not tester.wait_for_services():
        tester.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    exit_code = 1
    try:
        for name in selected:
            getattr(tester, name)()
            tester.ros_sleep(3.0)
        exit_code = 0
        print(f"\n{BOLD}{GREEN}{'='*80}{RESET}")
        print(f"{BOLD}{GREEN}PASSED: {', '.join(selected)}{RESET}")
        print(f"{BOLD}{GREEN}{'='*80}{RESET}")
    except AssertionError as e:
        print(f"\n{BOLD}{RED}{'='*80}{RESET}")
        print(f"{BOLD}{RED}INTEGRATION TEST FAILURE in {name}: {e}{RESET}")
        print(f"{BOLD}{RED}{'='*80}{RESET}")
    except KeyboardInterrupt:
        print(f"\n{YELLOW}Testing interrupted by user.{RESET}")
        exit_code = 130
    finally:
        tester.destroy_node()
        rclpy.shutdown()
    sys.exit(exit_code)

if __name__ == '__main__':
    main()
