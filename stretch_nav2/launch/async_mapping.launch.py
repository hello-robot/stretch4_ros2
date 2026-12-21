"""Map while navigating: slam_toolbox (online async) builds the map and Nav2 drives on it, so a person can
send goals on the map as it grows instead of teleoperating.

    ros2 launch stretch_nav2 async_mapping.launch.py use_rviz:=false

Save the map:  ros2 run nav2_map_server map_saver_cli -f ${HELLO_FLEET_PATH}/maps/<name>
(and, to extend it later, the slam_toolbox pose graph: /slam_toolbox/serialize_map).

Same driver, lidars, footprint and Nav2 parameters as navigation_mppi.launch.py, with Nav2's own
localization off (no map server, no AMCL): slam_toolbox publishes /map and map->odom instead.
slam_toolbox runs from include/slam_toolbox.launch.py with the same mapper_params_offline.yaml as
offline_mapping.launch.py, but as the async node (nav2_bringup's slam option would run it in sync mode).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from hello_helpers.multi_yaml import MultiYaml
from hello_helpers.launch_utils import launch_singleton


def scoped(action):
    """Contain an include's launch_arguments (see navigation_mppi.launch.py)."""
    return GroupAction([action])


def generate_launch_description():
    stretch_core_path = FindPackageShare('stretch_core')
    stretch_navigation_path = FindPackageShare('stretch_nav2')

    stretch_driver_launch = IncludeLaunchDescription(
        PathJoinSubstitution([stretch_core_path, 'launch', 'stretch_driver.launch.py']),
        launch_arguments={
            'broadcast_odom_tf': 'True',
            'mode': 'navigation',
            'action_timeout': LaunchConfiguration('action_timeout', default='30.0'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('launch_driver'))
    )

    hlidar_launch = IncludeLaunchDescription(
        PathJoinSubstitution([stretch_core_path, 'launch', 'dual_hesai.launch.py']),
        launch_arguments={
            'filter_type': 'sor_ransac',
            'tool_preset': LaunchConfiguration('tool_preset'),
            'use_rviz': 'false',
        }.items(),
    )

    footprint_launch = IncludeLaunchDescription(
        PathJoinSubstitution([stretch_core_path, 'launch', 'robot_footprint.launch.py']),
        launch_arguments={'tool_preset': LaunchConfiguration('tool_preset')}.items(),
    )

    slam_launch = IncludeLaunchDescription(
        PathJoinSubstitution([stretch_navigation_path, 'launch', 'include', 'slam_toolbox.launch.py']),
        launch_arguments={
            'slam_mode': 'async',
            # nav_core opens RViz with the navigation config; skip the SLAM-only one.
            'use_rviz': 'false',
        }.items(),
    )

    navigation_launch = IncludeLaunchDescription(
        PathJoinSubstitution([stretch_navigation_path, 'launch', 'include', 'nav_core.launch.py']),
        launch_arguments={
            # No map is loaded (use_localization false); nav_core still declares the argument.
            'map': '',
            'use_localization': 'False',
            'params_file': MultiYaml([
                PathJoinSubstitution([stretch_navigation_path, 'config', 'original_nav2_params.yaml']),
                PathJoinSubstitution([stretch_navigation_path, 'config', 'nav2_params_core.yaml']),
                PathJoinSubstitution([stretch_navigation_path, 'config', 'nav2_params_mppi.yaml']),
                PathJoinSubstitution([stretch_navigation_path, 'config', 'mppi_params.yaml']),
                PathJoinSubstitution([stretch_navigation_path, 'config', 'nav2_params_async_mapping.yaml']),
            ]),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'rviz_config': LaunchConfiguration('rviz_config'),
            'use_composition': LaunchConfiguration('use_composition'),
        }.items(),
    )

    return launch_singleton(LaunchDescription([
        DeclareLaunchArgument('action_timeout', default_value='30.0',
                              description='Default timeout (sec) for execution of joint traj action'),
        DeclareLaunchArgument('launch_driver', default_value='true', choices=['true', 'false'],
                              description='Start stretch_driver; set false when the caller already runs one'),
        DeclareLaunchArgument('tool_preset', default_value='auto',
                              description='Mounted tool preset for lidar self-filter: auto, sg4, pg4, tablet, or nil'),
        DeclareLaunchArgument('use_rviz', default_value='true', choices=['true', 'false'],
                              description='Start RViz with navigation; requires a graphical display'),
        DeclareLaunchArgument('rviz_config',
                              default_value=PathJoinSubstitution([stretch_navigation_path, 'rviz', 'navigation.rviz']),
                              description='Full path to the RViz config to load when use_rviz is true'),
        DeclareLaunchArgument('use_composition', default_value='True', choices=['True', 'False'],
                              description='Run Nav2 as composed components in a container'),
        scoped(stretch_driver_launch),
        scoped(hlidar_launch),
        scoped(footprint_launch),
        scoped(slam_launch),
        scoped(navigation_launch),
    ]), __file__)
