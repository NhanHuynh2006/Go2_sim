"""One command for a complete GPS-fusion run: simulation + localization + (optional) drive.

    # interactive
    ros2 launch go2_localization go2_gps_sim.launch.py rviz:=true

    # one logged experiment, no GUI
    ros2 launch go2_localization go2_gps_sim.launch.py \\
        headless:=true rviz:=false drive:=true log:=true \\
        gps_sigma:=3.0 seed:=2 run_name:=D_sigma3.0_seed2

The localization stack is started after a delay: Gazebo needs ~20 s before the
controllers are up and /odom, /imu/data and /gps/fix start flowing, and
navsat_transform latches its datum from the first fix it sees.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('rviz', default_value='false'),
    DeclareLaunchArgument('headless', default_value='false'),
    DeclareLaunchArgument('localization_delay', default_value='25.0',
                          description='s to wait for Gazebo + controllers before localizing'),
    DeclareLaunchArgument('drive', default_value='false',
                          description='run the open-loop waypoint driver'),
    DeclareLaunchArgument('drive_delay', default_value='35.0'),
    DeclareLaunchArgument('pattern', default_value='rectangle'),
    DeclareLaunchArgument('laps', default_value='1'),
    DeclareLaunchArgument('side_length', default_value='8.0'),
    DeclareLaunchArgument('short_side', default_value='5.0'),
    DeclareLaunchArgument('linear_speed', default_value='0.25'),
    DeclareLaunchArgument('angular_speed', default_value='0.4'),
    # Forwarded to gps_localization.launch.py
    DeclareLaunchArgument('use_gps', default_value='true'),
    DeclareLaunchArgument('use_leg_odom', default_value='true'),
    DeclareLaunchArgument('degrade_odom', default_value='false'),
    DeclareLaunchArgument('odom_scale_error', default_value='0.94'),
    DeclareLaunchArgument('odom_yaw_bias', default_value='0.3'),
    DeclareLaunchArgument('odom_yaw_walk', default_value='0.2'),
    DeclareLaunchArgument('gps_sigma', default_value='0.5'),
    DeclareLaunchArgument('gps_sigma_v', default_value='0.8'),
    DeclareLaunchArgument('gps_dropout', default_value='false'),
    DeclareLaunchArgument('dropout_start', default_value='30.0'),
    DeclareLaunchArgument('dropout_duration', default_value='10.0'),
    DeclareLaunchArgument('dropout_period', default_value='60.0'),
    DeclareLaunchArgument('seed', default_value='0'),
    DeclareLaunchArgument('log', default_value='false'),
    DeclareLaunchArgument('output_dir', default_value=os.path.expanduser('~/go2_experiments')),
    DeclareLaunchArgument('run_name', default_value=''),
    DeclareLaunchArgument('log_duration', default_value='0.0'),
    DeclareLaunchArgument('start_on_motion', default_value='false'),
]

FORWARDED = ('use_sim_time', 'use_gps', 'use_leg_odom', 'gps_sigma', 'gps_sigma_v',
             'degrade_odom', 'odom_scale_error', 'odom_yaw_bias', 'odom_yaw_walk',
             'gps_dropout', 'dropout_start', 'dropout_duration', 'dropout_period',
             'seed', 'log', 'output_dir', 'run_name', 'log_duration',
             'start_on_motion')


def launch_setup(context, *_args, **_kwargs):
    sim_launch = os.path.join(
        get_package_share_directory('unitree_go2_sim'), 'launch', 'unitree_go2_launch.py')
    loc_launch = os.path.join(
        get_package_share_directory('go2_localization'), 'launch', 'gps_localization.launch.py')

    # GroupAction (scoped by default) around every include: IncludeLaunchDescription
    # sets its launch_arguments in the *current* context, so an unscoped include
    # would leak 'use_gps: true' below into the localization include and quietly
    # turn the no-GPS baseline (config A) into a with-GPS run.
    sim = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'rviz': LaunchConfiguration('rviz'),
            'headless': LaunchConfiguration('headless'),
            # Hands the map->odom edge to the global EKF.
            'use_gps': 'true',
            'ground_truth': 'true',
        }.items(),
    )])

    localization = TimerAction(
        period=float(LaunchConfiguration('localization_delay').perform(context)),
        actions=[GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(loc_launch),
            launch_arguments={k: LaunchConfiguration(k) for k in FORWARDED}.items(),
        )])],
    )

    driver = TimerAction(
        period=float(LaunchConfiguration('drive_delay').perform(context)),
        actions=[Node(
            package='go2_localization',
            executable='waypoint_driver',
            name='waypoint_driver',
            output='screen',
            condition=IfCondition(LaunchConfiguration('drive')),
            parameters=[{
                'use_sim_time': True,
                'pattern': LaunchConfiguration('pattern').perform(context),
                'laps': int(LaunchConfiguration('laps').perform(context)),
                'side_length': float(LaunchConfiguration('side_length').perform(context)),
                'short_side': float(LaunchConfiguration('short_side').perform(context)),
                'linear_speed': float(LaunchConfiguration('linear_speed').perform(context)),
                'angular_speed': float(LaunchConfiguration('angular_speed').perform(context)),
            }],
        )],
    )

    return [sim, localization, driver]


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
