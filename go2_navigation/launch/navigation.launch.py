"""Nav2 for the Go2, wired for a quadruped that does not track its commands.

    ros2 launch go2_localization go2_gps_sim.launch.py headless:=true   # localisation
    ros2 launch go2_navigation navigation.launch.py                      # this file

Command path:

    controller_server ─▶ /cmd_vel_nav ─▶ cmd_vel_calibrator ─▶ /cmd_vel ─▶ CHAMP
    behavior_server  ─┘   (recoveries go through the same calibration)

The servers are declared here rather than included from `nav2_bringup` for two
reasons, both learned the hard way (FINDINGS F15):

* `navigation_launch.py` gives no way to remap `cmd_vel`, and the calibration
  step has to sit between Nav2 and the gait or the robot drives past its goal;
* its lifecycle manager calls `change_state` in the same instant it spawns the
  servers - here it fired 1.3 ms after `controller_server` started, before that
  node had created the service, and aborted the whole bringup. Ours waits.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, LogInfo, OpaqueFunction,
                            TimerAction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('params_file', default_value=''),
    DeclareLaunchArgument('scan', default_value='true',
                          description='run the cloud->LaserScan converter'),
    DeclareLaunchArgument('cloud_topic', default_value='/velodyne_points/points'),
    DeclareLaunchArgument('autostart', default_value='true'),
    DeclareLaunchArgument('startup_delay', default_value='12.0',
                          description='seconds before activating the servers'),
    DeclareLaunchArgument('bt_xml', default_value='',
                          description='behaviour tree; defaults to the quadruped one'),
    DeclareLaunchArgument('calibrate_cmd_vel', default_value='true',
                          description='scale Nav2 velocity commands for gait slip'),
    # Measured on this gait: 41 % of commanded linear speed, 59 % of commanded
    # yaw rate (go2_navigation/cmd_vel_calibrator --calibrate reproduces it).
    DeclareLaunchArgument('linear_gain', default_value='2.44'),
    DeclareLaunchArgument('angular_gain', default_value='1.70'),
]

LIFECYCLE_NODES = [
    'controller_server', 'smoother_server', 'planner_server',
    'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother',
]


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    use_sim_time = cfg('use_sim_time').lower() == 'true'
    pkg = get_package_share_directory('go2_navigation')
    params_file = cfg('params_file') or os.path.join(pkg, 'config', 'nav2_params.yaml')
    calibrate = cfg('calibrate_cmd_vel').lower() == 'true'
    # With calibration on, Nav2 publishes to /cmd_vel_nav and the calibrator owns
    # /cmd_vel. With it off, Nav2 drives /cmd_vel directly.
    nav_cmd_vel = '/cmd_vel_nav' if calibrate else '/cmd_vel'

    actions = []
    if cfg('scan').lower() == 'true':
        actions.append(Node(
            package='go2_localization', executable='pointcloud_to_scan',
            name='pointcloud_to_scan', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'cloud_topic': cfg('cloud_topic'),
                         'scan_topic': '/scan'}]))

    try:
        get_package_share_directory('nav2_bringup')
    except PackageNotFoundError:
        actions.append(LogInfo(msg=(
            'Nav2 is not installed — only the scan converter is running. Install it:\n'
            '  sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup '
            'ros-humble-nav2-smac-planner')))
        return actions

    bt_xml = cfg('bt_xml') or os.path.join(pkg, 'behavior_trees', 'navigate_go2.xml')
    common = [{'use_sim_time': use_sim_time}, params_file]

    actions += [
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen', parameters=common,
             remappings=[('cmd_vel', nav_cmd_vel)]),
        Node(package='nav2_smoother', executable='smoother_server',
             name='smoother_server', output='screen', parameters=common),
        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', output='screen', parameters=common),
        Node(package='nav2_behaviors', executable='behavior_server',
             name='behavior_server', output='screen', parameters=common,
             remappings=[('cmd_vel', nav_cmd_vel)]),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', output='screen',
             parameters=common + [{'default_nav_to_pose_bt_xml': bt_xml}]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen', parameters=common),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=common,
             remappings=[('cmd_vel', nav_cmd_vel),
                         ('cmd_vel_smoothed', '/cmd_vel_smoothed')]),
    ]

    if calibrate:
        actions.append(Node(
            package='go2_navigation', executable='cmd_vel_calibrator',
            name='cmd_vel_calibrator', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'input_topic': nav_cmd_vel,
                         'output_topic': '/cmd_vel',
                         'linear_gain': float(cfg('linear_gain')),
                         'angular_gain': float(cfg('angular_gain'))}]))

    if cfg('autostart').lower() == 'true':
        actions.append(TimerAction(period=float(cfg('startup_delay')), actions=[
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_go2', output='screen',
                 parameters=[{'use_sim_time': use_sim_time,
                              'autostart': True,
                              'bond_timeout': 20.0,
                              'attempt_respawn_reconnection': True,
                              'node_names': LIFECYCLE_NODES}])]))
    return actions


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
