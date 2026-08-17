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

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': cfg('use_sim_time'),
            'params_file': params_file,
            'autostart': cfg('autostart'),
            'use_composition': 'False',
        }.items(),
    ))
    return actions


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
