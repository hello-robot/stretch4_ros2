"""Click-to-pregrasp, with the cameras, lidars, driver and navigation it needs."""

import os

from hello_helpers.launch_utils import check_launch_singleton, launch_singleton
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

BOOL = ['true', 'false']


def include(package, launch_file, **arguments):
    """
    Include a launch file with only the given arguments, as plain strings.

    Not forwarding this file's own arguments matters: params_file, for one, would otherwise
    replace the included file's own params_file, such as the collision monitor's. That is also
    why the arguments must be strings: a LaunchConfiguration of this file's would be evaluated
    after they are cleared, and not be found.
    """
    return GroupAction([IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file]),
        launch_arguments=arguments.items(),
    )], forwarding=False)


def check_no_driver():
    """
    Fail if something else already runs the driver, such as web teleop or Nav2.

    Their driver would be reused, but not the rest: a second collision monitor, with the same
    name as theirs, never becomes active.
    """
    try:
        driver_free = check_launch_singleton('stretch_core/stretch_driver.launch.py', acquire=False)
    except Exception:
        return  # without stretch4_body there is no lock to check
    if not driver_free:
        raise RuntimeError(
            'The robot driver is already running, from another launch such as web teleop or '
            'navigation. Stop it, or pass launch_robot:=false to start only the pre-grasp nodes')


def launch_setup(context):
    def flag(name):
        return LaunchConfiguration(name).perform(context) == 'true'

    use_nav2 = flag('use_nav2')
    use_avoidance = flag('use_obstacle_avoidance')
    # The shell leaves a ~ after map:= as it is, and the map server would look for that folder.
    map_yaml = os.path.expanduser(LaunchConfiguration('map').perform(context))

    actions = []
    if flag('launch_robot'):
        check_no_driver()
        if use_nav2:
            if not map_yaml:
                raise RuntimeError('use_nav2:=true needs a map: pass map:=<path to the map yaml>')
            if not os.path.isfile(map_yaml):
                raise RuntimeError(f'There is no map at {map_yaml}')
            # Brings up the driver, the lidars and the collision monitor too.
            actions.append(include('stretch_nav2', 'navigation_mppi.launch.py',
                                   map=map_yaml,
                                   use_rviz=LaunchConfiguration('use_rviz').perform(context)))
        elif use_avoidance:
            # Brings up the driver and the lidars too.
            actions.append(include('stretch_nav2', 'collision_monitor.launch.py'))
        else:
            actions.append(include('stretch_core', 'stretch_driver.launch.py',
                                   broadcast_odom_tf='True'))
            # Not for avoiding obstacles: the head cameras' depth comes from the lidars.
            actions.append(include('stretch_core', 'dual_hesai.launch.py', use_rviz='false'))
        actions.append(include('stretch_core', 'luxonis.launch.py', use_center='true'))
        actions.append(include('stretch_core', 'gripper_camera.launch.py'))

    actions.append(Node(
        package='stretch_grasp', executable='rgbd_lookup.py', name='rgbd_lookup', output='screen'))
    actions.append(Node(
        package='stretch_grasp', executable='pregrasp_server.py', name='stretch_grasp',
        output='screen',
        parameters=[LaunchConfiguration('params_file').perform(context),
                    {'use_nav2': use_nav2, 'use_obstacle_avoidance': use_avoidance}]))
    if flag('use_click_ui'):
        actions.append(Node(
            package='stretch_grasp', executable='click_ui.py', name='stretch_grasp_click_ui',
            output='screen'))
    return actions


def generate_launch_description():
    return launch_singleton(LaunchDescription([
        DeclareLaunchArgument(
            'use_nav2', default_value='false', choices=BOOL,
            description='Drive to objects with Nav2, around obstacles. Needs a map. '
                        'Otherwise drive in a straight line'),
        DeclareLaunchArgument(
            'use_obstacle_avoidance', default_value='true', choices=BOOL,
            description='Stop short of obstacles when driving without Nav2, and on the final '
                        'approach after it'),
        DeclareLaunchArgument(
            'map', default_value='', description='Map yaml file, for use_nav2'),
        DeclareLaunchArgument(
            'launch_robot', default_value='true', choices=BOOL,
            description='Start the driver, cameras, lidars and navigation. Set to false when '
                        'something else already does'),
        DeclareLaunchArgument(
            'use_click_ui', default_value='true', choices=BOOL,
            description='Open a window to click objects in'),
        DeclareLaunchArgument(
            'use_rviz', default_value='false', choices=BOOL, description='Start RViz with Nav2'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('stretch_grasp'), 'config', 'pregrasp.yaml']),
            description='Parameters of the pre-grasp action server'),
        OpaqueFunction(function=launch_setup),
    ]), __file__)
