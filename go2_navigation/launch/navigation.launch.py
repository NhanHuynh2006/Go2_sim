"""Phase 5: Nav2 on top of the GPS-anchored localization.

    ros2 launch go2_localization go2_gps_sim.launch.py rviz:=true   # terminal 1
    ros2 launch go2_navigation navigation.launch.py                 # terminal 2
    ros2 run go2_navigation gps_waypoint_follower -- --lat 10.85065 --lon 106.77190

Nav2 needs /scan for the costmaps' obstacle layer, so the scan converter from
go2_localization runs here too (set scan:=false if something else provides it).
Localization stays with the global EKF — no AMCL, no map server: outdoors the map
frame comes from GPS.

Nav2 is not installed by this repo:

    sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup \\
                        ros-humble-nav2-smac-planner
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('params_file', default_value=''),
    DeclareLaunchArgument('scan', default_value='true',
                          description='run the point-cloud to LaserScan converter'),
    DeclareLaunchArgument('cloud_topic', default_value='/velodyne_points/points'),
    DeclareLaunchArgument('autostart', default_value='true'),
    DeclareLaunchArgument('startup_delay', default_value='12.0',
                          description='seconds to wait before activating the '
                                      'Nav2 servers (they must exist first)'),
]


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    use_sim_time = cfg('use_sim_time').lower() == 'true'
    params_file = cfg('params_file') or os.path.join(
        get_package_share_directory('go2_navigation'), 'config', 'nav2_params.yaml')

    actions = []
    if cfg('scan').lower() == 'true':
        actions.append(Node(
            package='go2_localization', executable='pointcloud_to_scan',
            name='pointcloud_to_scan', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'cloud_topic': cfg('cloud_topic'),
                         'scan_topic': '/scan'}],
        ))

    try:
        nav2_bringup = get_package_share_directory('nav2_bringup')
    except PackageNotFoundError:
        actions.append(LogInfo(msg=(
            'Nav2 is not installed — only the scan converter is running. Install it:\n'
            '  sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup '
            'ros-humble-nav2-smac-planner')))
        return actions

    # Nav2's own bringup starts the servers and the lifecycle manager together,
    # and the manager calls change_state as soon as it starts. On this machine it
    # fired 1.3 ms after launching controller_server - before that node had even
    # created its service - and declared "Failed to bring up all requested
    # nodes", while the servers went on configuring quite happily. Bringing the
    # stack up in two stages removes the race: servers first (autostart off),
    # then a manager of our own once they exist.
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': cfg('use_sim_time'),
            'params_file': params_file,
            'autostart': 'False',
            'use_composition': 'False',
        }.items(),
    ))

    if cfg('autostart').lower() == 'true':
        actions.append(TimerAction(period=float(cfg('startup_delay')), actions=[
            Node(
                package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name='lifecycle_manager_go2', output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': True,
                    'bond_timeout': 20.0,
                    'attempt_respawn_reconnection': True,
                    'node_names': [
                        'controller_server',
                        'smoother_server',
                        'planner_server',
                        'behavior_server',
                        'bt_navigator',
                        'waypoint_follower',
                        'velocity_smoother',
                    ],
                }],
            ),
        ]))
    return actions


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
