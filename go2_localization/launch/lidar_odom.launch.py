"""Phase 2.6: every odometry source on the same trajectory, scored against truth.

    # 1) build the two LiDAR pipelines once (neither is part of this repository)
    #    KISS-ICP:   git clone https://github.com/PRBonn/kiss-icp
    #    FAST-LIO2:  git clone https://github.com/Ericsii/FAST_LIO --recurse-submodules
    #                (needs livox_ros_driver2 + Livox-SDK2 and pcl_ros; see STACK.md)

    # 2) simulation with localisation, in a world with vertical structure
    ros2 launch go2_localization go2_gps_sim.launch.py headless:=true \
        world:=$(ros2 pkg prefix unitree_go2_description)/share/unitree_go2_description/worlds/urban.sdf

    # 3) LiDAR odometry (both) + a logger that records all four sources
    ros2 launch go2_localization lidar_odom.launch.py log:=true run_name:=lidar_cmp

Both pipelines read `/velodyne_points/points_t` from `cloud_timestamper`, which
adds the per-point `time` field Gazebo omits and drops the ~48 % of points it
leaves at inf/NaN (FINDINGS F6, F14). Neither publishes TF: the global EKF owns
`map -> odom`, and a second publisher on that edge breaks every lookup.

Parameters live in `config/kiss_icp_go2.yaml` and `config/fast_lio_go2.yaml`;
this launch does not re-declare them, because a dict passed after a parameter
file silently overrides the file.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('raw_cloud_topic', default_value='/velodyne_points/points'),
    DeclareLaunchArgument('cloud_topic', default_value='/velodyne_points/points_t',
                          description='the repaired cloud both pipelines consume'),
    DeclareLaunchArgument('timestamper', default_value='true',
                          description='run cloud_timestamper (needed by both)'),
    DeclareLaunchArgument('kiss_icp', default_value='true'),
    DeclareLaunchArgument('fast_lio', default_value='true'),
    DeclareLaunchArgument('kiss_params', default_value=''),
    DeclareLaunchArgument('fast_lio_config', default_value='go2.yaml'),
    DeclareLaunchArgument('log', default_value='false'),
    DeclareLaunchArgument('output_dir', default_value=os.path.expanduser('~/go2_experiments')),
    DeclareLaunchArgument('run_name', default_value='lidar_comparison'),
    DeclareLaunchArgument('log_duration', default_value='0.0'),
    DeclareLaunchArgument('start_on_motion', default_value='true',
                          description='begin the log window when the robot moves, '
                                      'not when this launch starts'),
]


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    def on(name):
        return cfg(name).lower() == 'true'

    use_sim_time = on('use_sim_time')
    pkg = get_package_share_directory('go2_localization')
    actions = []

    if on('timestamper'):
        actions.append(Node(
            package='go2_localization', executable='cloud_timestamper',
            name='cloud_timestamper', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'input_topic': cfg('raw_cloud_topic'),
                         'output_topic': cfg('cloud_topic')}]))

    sources = ['ekf:/odometry/global', 'legodom:/odom', 'gps:/odometry/gps']

    if on('kiss_icp'):
        try:
            get_package_share_directory('kiss_icp')
            params = cfg('kiss_params') or os.path.join(pkg, 'config', 'kiss_icp_go2.yaml')
            actions.append(Node(
                package='kiss_icp', executable='kiss_icp_node', name='kiss_icp_node',
                output='screen',
                remappings=[('pointcloud_topic', cfg('cloud_topic'))],
                # The file first, then only use_sim_time: anything added after a
                # parameter file wins over it.
                parameters=[params, {'use_sim_time': use_sim_time}]))
            sources.append('kiss_icp:/kiss/odometry')
        except PackageNotFoundError:
            actions.append(LogInfo(msg=(
                'kiss_icp is not built; skipping it. '
                'cd ~/ros2_ws/src && git clone https://github.com/PRBonn/kiss-icp')))

    if on('fast_lio'):
        try:
            fl = get_package_share_directory('fast_lio')
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(fl, 'launch', 'mapping.launch.py')),
                launch_arguments={'config_file': cfg('fast_lio_config'),
                                  'use_sim_time': cfg('use_sim_time'),
                                  'rviz': 'false'}.items()))
            sources.append('fast_lio:/Odometry')
        except PackageNotFoundError:
            actions.append(LogInfo(msg=(
                'fast_lio is not built; skipping it. See docs/STACK.md for the '
                'livox_ros_driver2 / Livox-SDK2 / pcl_ros chain it needs.')))

    if on('log'):
        actions.append(Node(
            package='go2_localization', executable='traj_logger',
            name='traj_logger_lidar', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'output_dir': cfg('output_dir'),
                         'run_name': cfg('run_name'),
                         'duration': float(cfg('log_duration')),
                         'start_on_motion': on('start_on_motion'),
                         'sources': sources}]))
    return actions


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
