"""Phase 2.6: LiDAR odometry (KISS-ICP) side by side with the other estimators.

    # 1) build KISS-ICP once (it is not part of this repository)
    cd ~/ros2_ws/src && git clone https://github.com/PRBonn/kiss-icp
    cd ~/ros2_ws && colcon build --packages-select kiss_icp && source install/setup.bash

    # 2) simulation + GPS fusion
    ros2 launch go2_localization go2_gps_sim.launch.py drive:=true

    # 3) LiDAR odometry + a logger that records all four sources against ground truth
    ros2 launch go2_localization lidar_odom.launch.py log:=true run_name:=lidar_cmp

KISS-ICP is deliberately kept off the TF tree (`publish_odom_tf:=false`): the
global EKF owns `map->odom` and a second publisher would fight it. Its pose is
consumed as a topic and scored like any other estimate.

The Velodyne cloud has no per-point `time` field (see FINDINGS.md F6), so
de-skewing is disabled — at 0.25 m/s the robot moves ~2.5 cm per scan, which is
below the voxel size anyway.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('cloud_topic', default_value='/velodyne_points/points'),
    DeclareLaunchArgument('base_frame', default_value='base_link'),
    DeclareLaunchArgument('lidar_odom_frame', default_value='odom_lidar'),
    DeclareLaunchArgument('max_range', default_value='60.0'),
    DeclareLaunchArgument('min_range', default_value='0.5'),
    DeclareLaunchArgument('deskew', default_value='false'),
    DeclareLaunchArgument('log', default_value='false'),
    DeclareLaunchArgument('output_dir', default_value=os.path.expanduser('~/go2_experiments')),
    DeclareLaunchArgument('run_name', default_value='lidar_comparison'),
    DeclareLaunchArgument('log_duration', default_value='0.0'),
]


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    use_sim_time = cfg('use_sim_time').lower() == 'true'
    actions = []

    try:
        get_package_share_directory('kiss_icp')
    except PackageNotFoundError:
        return [LogInfo(msg=(
            'kiss_icp is not built. Clone and build it first:\n'
            '  cd ~/ros2_ws/src && git clone https://github.com/PRBonn/kiss-icp\n'
            '  cd ~/ros2_ws && colcon build --packages-select kiss_icp'))]

    actions.append(Node(
        package='kiss_icp',
        executable='kiss_icp_node',
        name='kiss_icp_node',
        output='screen',
        remappings=[('pointcloud_topic', cfg('cloud_topic'))],
        parameters=[{
            'use_sim_time': use_sim_time,
            'base_frame': cfg('base_frame'),
            'lidar_odom_frame': cfg('lidar_odom_frame'),
            # The global EKF owns map->odom; KISS-ICP stays off the TF tree.
            'publish_odom_tf': False,
            'invert_odom_tf': False,
            'position_covariance': 0.1,
            'orientation_covariance': 0.1,
            'max_range': float(cfg('max_range')),
            'min_range': float(cfg('min_range')),
            'deskew': cfg('deskew').lower() == 'true',
        }],
    ))

    if cfg('log').lower() == 'true':
        actions.append(Node(
            package='go2_localization', executable='traj_logger', name='traj_logger_lidar',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'output_dir': cfg('output_dir'),
                'run_name': cfg('run_name'),
                'duration': float(cfg('log_duration')),
                'sources': [
                    'ekf:/odometry/global',
                    'legodom:/odom',
                    'gps:/odometry/gps',
                    'lidar:/kiss/odometry',
                ],
            }],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
