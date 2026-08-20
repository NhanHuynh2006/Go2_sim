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

Pick the sensor with `sensor:=velodyne|l1|camera`:

    ros2 launch go2_localization lidar_odom.launch.py sensor:=l1 log:=true

Measured on the same rectangle in `urban.sdf` (FINDINGS F20): the Go2's own L1
reaches 0.031 m with FAST-LIO, against 0.027 m for an added VLP-16 — so the extra
LiDAR buys almost nothing. The depth camera reaches 3.257 m and covers only 24 %
of the robot's surroundings.

Both LiDAR pipelines read the repaired cloud from `cloud_timestamper`, which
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
    DeclareLaunchArgument('sensor', default_value='velodyne',
                          description="velodyne (added VLP-16) | l1 (the Go2's own "
                                      'LiDAR) | camera (RealSense depth cloud)'),
    DeclareLaunchArgument('raw_cloud_topic', default_value='',
                          description='overrides whatever `sensor` selects'),
    DeclareLaunchArgument('cloud_topic', default_value='',
                          description='repaired cloud; defaults to <raw>_t for the '
                                      'chosen sensor'),
    DeclareLaunchArgument('timestamper', default_value='true',
                          description='run cloud_timestamper (needed by both)'),
    DeclareLaunchArgument('kiss_icp', default_value='true'),
    DeclareLaunchArgument('fast_lio', default_value='true'),
    DeclareLaunchArgument('kiss_params', default_value=''),
    DeclareLaunchArgument('fast_lio_config', default_value='',
                          description='overrides the config `sensor` selects'),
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

    # Which cloud each sensor publishes, and which FAST-LIO config matches it.
    # The extrinsics differ a lot: the Velodyne sits level on the trunk, the L1
    # is bolted into the head at 165 deg of roll and 90 deg of yaw. Handing
    # FAST-LIO the wrong one makes it diverge to five figures (FINDINGS F20).
    # raw topic, repaired topic, FAST-LIO config. The repaired topic has to
    # match what the config expects, or the pipeline subscribes to a topic
    # nobody publishes and reports nothing at all - which looks exactly like a
    # crash and is much harder to notice.
    SENSORS = {
        'velodyne': ('/velodyne_points/points', '/velodyne_points/points_t', 'go2.yaml'),
        'l1':       ('/unitree_lidar/points',   '/unitree_lidar/points_t',   'go2_l1.yaml'),
        'camera':   ('/d455/points',            '/d455/points_t',            ''),
    }
    sensor = cfg('sensor')
    if sensor not in SENSORS:
        actions.append(LogInfo(msg=f'unknown sensor "{sensor}", using velodyne'))
        sensor = 'velodyne'
    default_raw, default_repaired, default_fl_config = SENSORS[sensor]
    raw_topic = cfg('raw_cloud_topic') or default_raw
    cloud_topic = cfg('cloud_topic') or default_repaired
    fl_config = cfg('fast_lio_config') or default_fl_config

    if on('timestamper'):
        actions.append(Node(
            package='go2_localization', executable='cloud_timestamper',
            name='cloud_timestamper', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'input_topic': raw_topic,
                         'output_topic': cloud_topic}]))

    sources = ['ekf:/odometry/global', 'legodom:/odom', 'gps:/odometry/gps']

    if on('kiss_icp'):
        try:
            get_package_share_directory('kiss_icp')
            params = cfg('kiss_params') or os.path.join(pkg, 'config', 'kiss_icp_go2.yaml')
            actions.append(Node(
                package='kiss_icp', executable='kiss_icp_node', name='kiss_icp_node',
                output='screen',
                remappings=[('pointcloud_topic', cloud_topic)],
                # The file first, then only use_sim_time: anything added after a
                # parameter file wins over it.
                parameters=[params, {'use_sim_time': use_sim_time}]))
            sources.append('kiss_icp:/kiss/odometry')
        except PackageNotFoundError:
            actions.append(LogInfo(msg=(
                'kiss_icp is not built; skipping it. '
                'cd ~/ros2_ws/src && git clone https://github.com/PRBonn/kiss-icp')))

    if on('fast_lio') and not fl_config:
        actions.append(LogInfo(msg=(
            f'no FAST-LIO config for sensor "{sensor}" — it expects a spinning '
            'LiDAR, and a depth camera is not one. Skipping it.')))
    elif on('fast_lio'):
        try:
            fl = get_package_share_directory('fast_lio')
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(fl, 'launch', 'mapping.launch.py')),
                launch_arguments={'config_file': fl_config,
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
