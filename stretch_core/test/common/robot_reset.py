import warnings

from action_msgs.msg import GoalStatus
from common.client_nodes.fjt_client import FJTClient
from common.client_nodes.param_client import ParamClient
from common.client_nodes.service_client import ServiceClientNode
from std_srvs.srv import SetBool, Trigger

STOWED_POSE: dict[str, float] = {
    'arm_joint': 0.05,
    'lift_joint': 0.5,
    'wrist_yaw_joint': 0.0,
    'wrist_pitch_joint': 0.0,
    'wrist_roll_joint': 0.0,
}


def reset_robot_to_default() -> None:
    """
    Steps: stop motion, release runstop, set mode 'active' and every joint_mode.* to
    'position', then move to STOWED_POSE.

    Catches ``Exception`` and warns, so a driver/connection failure during teardown does not
    mask the underlying test result.
    """
    service_client: ServiceClientNode | None = None
    param_client: ParamClient | None = None
    fjt_client: FJTClient | None = None
    try:
        service_client = ServiceClientNode('robot_reset_service_client')
        if service_client.wait_for_service(Trigger, '/stop_the_robot', timeout_sec=2.0):
            service_client.call_service(Trigger, '/stop_the_robot', Trigger.Request())
        if service_client.wait_for_service(SetBool, '/runstop_the_robot', timeout_sec=2.0):
            service_client.call_service(SetBool, '/runstop_the_robot', SetBool.Request(data=False))

        param_client = ParamClient('robot_reset_param_client')
        joint_mode_params = param_client.list_driver_parameters('joint_mode')
        if joint_mode_params is None:
            raise RuntimeError('Could not list the driver\'s joint_mode.* parameters')
        if not joint_mode_params:
            raise RuntimeError('The driver has no joint_mode.* parameters to reset')
        defaults = {'mode': 'active', **{name: 'position' for name in joint_mode_params}}
        failed = param_client.set_driver_parameters(defaults)
        if failed:
            raise RuntimeError(f'Failed to set {failed}')

        fjt_client = FJTClient('robot_reset_fjt_client')
        if not fjt_client.wait_for_mode('active', timeout=5.0):
            raise RuntimeError(f"Driver did not return to 'active' mode (mode is '{fjt_client.mode}')")
        result = fjt_client.move_to_configuration(STOWED_POSE, blocking=True)
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Move to STOWED_POSE ended with status {result.status}: {result.result.error_string}')
    except Exception as exc:
        warnings.warn(f'Failed to reset robot to default state: {type(exc).__name__}: {exc}', stacklevel=2)
    finally:
        if fjt_client is not None:
            fjt_client.destroy_node()
        if param_client is not None:
            param_client.destroy_node()
        if service_client is not None:
            service_client.destroy_node()
