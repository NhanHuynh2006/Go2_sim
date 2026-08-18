"""Phase 2 fast path: Velodyne cloud -> LaserScan -> slam_toolbox (2D map).

    ros2 launch unitree_go2_sim unitree_go2_launch.py rviz:=true     # terminal 1
    ros2 launch go2_localization slam_2d.launch.py                   # terminal 2

slam_toolbox owns map->odom here, so the simulation must be started with
use_gps:=true (which drops the static map->odom publisher) — or run this instead
of, not next to, the global EKF: two things publishing map->odom is the number
one cause of a robot that teleports in RViz.

If ros-humble-slam-toolbox is not installed the scan converter still runs, so the
/scan topic can be inspected on its own:

    sudo apt install -y ros-humble-slam-toolbox
"""

import os
import shutil

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('cloud_topic', default_value='/velodyne_points/points'),
    DeclareLaunchArgument('scan_topic', default_value='/scan'),
    DeclareLaunchArgument('min_height', default_value='-0.2'),
    DeclareLaunchArgument('max_height', default_value='0.5'),
    DeclareLaunchArgument('range_max', default_value='30.0'),
    DeclareLaunchArgument('use_native_converter', default_value='true',
                          description='use pointcloud_to_laserscan if it is installed'),
    DeclareLaunchArgument('slam', default_value='true',
                          description='also start slam_toolbox'),
]


def _has_pkg(name):
    try:
        get_package_share_directory(name)
        return True
    except PackageNotFoundError:
        return False


def launch_setup(context, *_args, **_kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    cloud_topic = LaunchConfiguration('cloud_topic').perform(context)
    scan_topic = LaunchConfiguration('scan_topic').perform(context)
    params = {
        'use_sim_time': use_sim_time,
        'min_height': float(LaunchConfiguration('min_height').perform(context)),
        'max_height': float(LaunchConfiguration('max_height').perform(context)),
        'range_max': float(LaunchConfiguration('range_max').perform(context)),
    }

    actions = []
    prefer_native = (LaunchConfiguration('use_native_converter').perform(context).lower()
                     == 'true')
    if prefer_native and _has_pkg('pointcloud_to_laserscan'):
        actions.append(Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            output='screen',
            parameters=[dict(params, target_frame='base_link',
                             angle_min=-3.14159, angle_max=3.14159,
                             range_min=0.3, transform_tolerance=0.05)],
            remappings=[('cloud_in', cloud_topic), ('scan', scan_topic)],
        ))
    else:
        actions.append(Node(
            package='go2_localization',
            executable='pointcloud_to_scan',
            name='pointcloud_to_scan',
            output='screen',
            parameters=[dict(params, cloud_topic=cloud_topic, scan_topic=scan_topic)],
        ))

    if LaunchConfiguration('slam').perform(context).lower() == 'true':
        if _has_pkg('slam_toolbox'):
            actions.append(Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'odom_frame': 'odom',
                    'map_frame': 'map',
                    # base_link, not base_footprint: on this robot CHAMP puts the
                    # full body orientation (yaw included) on
                    # base_footprint->base_link, so a scan expressed in
                    # base_footprint has the robot's heading subtracted out and
                    # scan matching never converges. Same defect as FINDINGS F10.
                    'base_frame': 'base_link',
                    'scan_topic': scan_topic,
                    'mode': 'mapping',
                    'resolution': 0.05,
                    'max_laser_range': params['range_max'],
                    'minimum_travel_distance': 0.3,
                    'minimum_travel_heading': 0.3,
                    'transform_publish_period': 0.02,
                    'map_update_interval': 2.0,
                }],
            ))
        else:
            actions.append(LogInfo(msg=(
                'slam_toolbox is not installed — only the scan converter is running. '
                'Install it with: sudo apt install -y ros-humble-slam-toolbox')))

    if not shutil.which('ros2'):        # pragma: no cover - defensive
        actions.append(LogInfo(msg=f'ros2 CLI not on PATH ({os.environ.get("PATH")})'))
    return actions


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
