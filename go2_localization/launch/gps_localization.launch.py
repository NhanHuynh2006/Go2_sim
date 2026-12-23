"""Global (map-frame) localization stack: GPS relay + navsat_transform + global EKF.

Assumes the simulation is already running with use_gps:=true, e.g.

    ros2 launch unitree_go2_sim unitree_go2_launch.py use_gps:=true
    ros2 launch go2_localization gps_localization.launch.py

Everything the experiment matrix varies is a launch argument here, so a whole
sweep runs without touching a single file.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Leg odometry contribution to the global EKF: vx, vy, vyaw only.
LEG_ODOM_CONFIG = [False, False, False,
                   False, False, False,
                   True, True, False,
                   False, False, True,
                   False, False, False]
NO_ODOM_CONFIG = [False] * 15

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('use_gps', default_value='true',
                          description='false = drift baseline (config A): no GPS at all'),
    DeclareLaunchArgument('use_leg_odom', default_value='true',
                          description='false = ablation (config G): global EKF ignores /odom'),
    # In simulation CHAMP's leg odometry is accurate to 0.6 % of path, which no
    # real quadruped manages; with odometry that good, GPS fusion has nothing to
    # correct. odom_degrader adds the scale error and heading drift a real Go2
    # shows, so the comparison measures something that transfers to hardware.
    DeclareLaunchArgument('degrade_odom', default_value='false'),
    DeclareLaunchArgument('odom_scale_error', default_value='0.94'),
    DeclareLaunchArgument('odom_yaw_bias', default_value='0.3',
                          description='deg/s of systematic heading drift'),
    DeclareLaunchArgument('odom_yaw_walk', default_value='0.2',
                          description='deg/sqrt(s) of heading random walk'),
    DeclareLaunchArgument('gps_sigma', default_value='0.5',
                          description='target horizontal GPS noise [m], >= 0.5 (the SDF value)'),
    DeclareLaunchArgument('gps_sigma_v', default_value='0.8'),
    DeclareLaunchArgument('gps_dropout', default_value='false'),
    DeclareLaunchArgument('dropout_start', default_value='30.0'),
    DeclareLaunchArgument('dropout_duration', default_value='10.0'),
    DeclareLaunchArgument('dropout_period', default_value='60.0'),
    DeclareLaunchArgument('seed', default_value='0'),
    DeclareLaunchArgument('log', default_value='false',
                          description='record ground truth + estimates to CSV/TUM'),
    DeclareLaunchArgument('output_dir', default_value=os.path.expanduser('~/go2_experiments')),
    DeclareLaunchArgument('run_name', default_value=''),
    DeclareLaunchArgument('log_duration', default_value='0.0'),
    # Default off so the recorded experiment matrix stays reproducible: every
    # run in it counts its window from launch. Turn it on for a manual run,
    # where the driver usually starts after the logger.
    DeclareLaunchArgument('start_on_motion', default_value='false'),
    DeclareLaunchArgument('ground_truth', default_value='true'),
]


def _bool(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def _float(context, name):
    return float(LaunchConfiguration(name).perform(context))


def launch_setup(context, *_args, **_kwargs):
    pkg = get_package_share_directory('go2_localization')
    ekf_config = os.path.join(pkg, 'config', 'global_ekf.yaml')

    use_sim_time = _bool(context, 'use_sim_time')
    use_gps = _bool(context, 'use_gps')
    use_leg_odom = _bool(context, 'use_leg_odom')

    nodes = []

    if use_gps:
        nodes.append(Node(
            package='go2_localization',
            executable='gps_covariance_relay',
            name='gps_covariance_relay',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'horizontal_stddev': _float(context, 'gps_sigma'),
                'vertical_stddev': _float(context, 'gps_sigma_v'),
                'seed': int(LaunchConfiguration('seed').perform(context)),
                'dropout_enabled': _bool(context, 'gps_dropout'),
                'dropout_start': _float(context, 'dropout_start'),
                'dropout_duration': _float(context, 'dropout_duration'),
                'dropout_period': _float(context, 'dropout_period'),
            }],
        ))
        nodes.append(Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform_node',
            output='screen',
            parameters=[ekf_config, {'use_sim_time': use_sim_time}],
            remappings=[
                ('imu', '/imu/data'),
                ('gps/fix', '/gps/fix_cov'),
                ('odometry/filtered', '/odometry/global'),
                ('odometry/gps', '/odometry/gps'),
                ('gps/filtered', '/gps/filtered'),
            ],
        ))

    degrade = _bool(context, 'degrade_odom')
    odom_topic = '/odom/degraded' if degrade else '/odom'
    if degrade:
        nodes.append(Node(
            package='go2_localization',
            executable='odom_degrader',
            name='odom_degrader',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'input_topic': '/odom',
                'output_topic': '/odom/degraded',
                'scale_error': float(LaunchConfiguration('odom_scale_error').perform(context)),
                'yaw_bias_deg_s': float(LaunchConfiguration('odom_yaw_bias').perform(context)),
                'yaw_walk_deg_sqrt_s': float(LaunchConfiguration('odom_yaw_walk').perform(context)),
                'seed': int(LaunchConfiguration('seed').perform(context)),
            }],
        ))

    nodes.append(Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_map',
        output='screen',
        parameters=[
            ekf_config,
            {
                'use_sim_time': use_sim_time,
                'odom0': odom_topic,
                'odom0_config': LEG_ODOM_CONFIG if use_leg_odom else NO_ODOM_CONFIG,
            },
        ],
        remappings=[('odometry/filtered', '/odometry/global')],
    ))

    if _bool(context, 'ground_truth'):
        nodes.append(Node(
            package='go2_localization',
            executable='ground_truth_odom',
            name='ground_truth_odom',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ))

    if _bool(context, 'log'):
        nodes.append(Node(
            package='go2_localization',
            executable='traj_logger',
            name='traj_logger',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'output_dir': LaunchConfiguration('output_dir').perform(context),
                'run_name': LaunchConfiguration('run_name').perform(context),
                'duration': _float(context, 'log_duration'),
                'start_on_motion': _bool(context, 'start_on_motion'),
                # With degradation on, the filter eats /odom/degraded, so that is
                # the odometry whose accuracy the table should report; the clean
                # stream is kept alongside it as `legodom_raw` to show how much
                # was taken away.
                'sources': ([
                    'ekf:/odometry/global',
                    'legodom:/odom/degraded',
                    'legodom_raw:/odom',
                    'gps:/odometry/gps',
                ] if degrade else [
                    'ekf:/odometry/global',
                    'legodom:/odom',
                    'gps:/odometry/gps',
                ]),
            }],
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
