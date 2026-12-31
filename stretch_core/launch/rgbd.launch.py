import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from hello_helpers.launch_utils import get_rviz_node, launch_singleton


def is_launch_config_true(context, name):
    return LaunchConfiguration(name).perform(context) == "true"


def generate_launch_description():
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="If true, launch Rviz2 automatically.",
    )

    use_left = DeclareLaunchArgument(
        "use_left",
        default_value="true",
        description="If true, stream the left head camera.",
    )
    use_right = DeclareLaunchArgument(
        "use_right",
        default_value="true",
        description="If true, stream the right head camera.",
    )
    use_center = DeclareLaunchArgument(
        "use_center",
        default_value="false",
        description="If true, stream the center head camera.",
    )
    use_gripper = DeclareLaunchArgument(
        "use_gripper",
        default_value="false",
        description="If true, stream the gripper camera.",
    )

    launch_args = [
        use_rviz_arg,
        use_left,
        use_right,
        use_center,
        use_gripper,
    ]

    return launch_singleton(LaunchDescription(launch_args + [OpaqueFunction(function=launch_setup)]), __file__)


def launch_setup(context, *args, **kwargs):
    is_use_left = is_launch_config_true(context, "use_left")
    is_use_right = is_launch_config_true(context, "use_right")
    is_use_center = is_launch_config_true(context, "use_center")
    is_use_gripper = is_launch_config_true(context, "use_gripper")

    # The node reads the cameras and lidars through the Stretch Body Server, so it does not need
    # luxonis.launch.py, gripper_camera.launch.py or dual_hesai.launch.py.
    rgbd_node = Node(
        package="stretch_core",
        executable="rgbd_node",
        name="rgbd_camera_node",
        parameters=[
            {
                "use_left": is_use_left,
                "use_right": is_use_right,
                "use_center": is_use_center,
                "use_gripper": is_use_gripper,
            }
        ],
        output="both",
    )

    rviz_config_path = os.path.join(
        get_package_share_directory("stretch_core"), "rviz", "rgbd.rviz"
    )

    return [rgbd_node] + get_rviz_node(rviz_config_path)
