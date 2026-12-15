"""Localization tools next to AMCL on a static map (stretch_nav2/localization_tools.py)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# The scan AMCL uses (scan_topic in nav2_params_core.yaml).
SCAN_TOPIC = '/scan_filtered'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'localization_params',
            default_value=PathJoinSubstitution(
                [FindPackageShare('stretch_nav2'), 'config', 'localization.yaml']),
            description='Parameter file for the localization tools',
        ),
        Node(
            package='stretch_nav2',
            executable='localization_tools.py',
            name='localization_tools',
            parameters=[LaunchConfiguration('localization_params')],
            remappings=[('scan', SCAN_TOPIC)],
            output='screen',
        ),
    ])
