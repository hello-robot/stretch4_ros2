"""Localization tools that run next to AMCL on a static map.

  localization_monitor        scores the current pose against the scan after every initial pose
                              and on localization/check
  static_global_localization  finds the robot on the map from one scan, on request
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# The scan AMCL uses (scan_topic in nav2_params_core.yaml).
SCAN_TOPIC = '/scan_filtered'


def generate_launch_description():
    params = LaunchConfiguration('localization_params')
    return LaunchDescription([
        DeclareLaunchArgument(
            'localization_params',
            default_value=PathJoinSubstitution(
                [FindPackageShare('stretch_nav2'), 'config', 'localization.yaml']),
            description='Parameter file for the localization monitor and global localization',
        ),
        Node(
            package='stretch_nav2',
            executable='localization_monitor.py',
            name='localization_monitor',
            parameters=[params],
            remappings=[('scan', SCAN_TOPIC)],
            output='screen',
        ),
        Node(
            package='stretch_nav2',
            executable='static_global_localization.py',
            name='static_global_localization',
            parameters=[params],
            remappings=[('scan', SCAN_TOPIC)],
            output='screen',
        ),
    ])
