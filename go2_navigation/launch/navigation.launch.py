"""Nav2 for the Go2, wired for a quadruped that does not track its commands.

    ros2 launch go2_localization go2_gps_sim.launch.py headless:=true   # localisation
    ros2 launch go2_navigation navigation.launch.py                      # this file

Command path:

    sim:   controller_server ─▶ /cmd_vel_nav ─▶ cmd_vel_calibrator ─▶ /cmd_vel ─▶ CHAMP
           behavior_server  ─┘   (recoveries go through the same calibration)

    real:  controller_server ─▶ /cmd_vel_nav ─▶ velocity_smoother ─▶ /go2/cmd_vel ─▶ bridge
           behavior_server  ─┘   (calibrate_cmd_vel:=false smooth_cmd_vel:=true
                                   cmd_vel_topic:=/go2/cmd_vel - go2_bringup/go2_real.launch.py)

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
    DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel',
                          description='where the robot listens (real Go2: /go2/cmd_vel)'),
    DeclareLaunchArgument('smooth_cmd_vel', default_value='false',
                          description='drive the robot from velocity_smoother, not the controller'),
    # Measured on this gait: 41 % of commanded linear speed, 59 % of commanded
    # yaw rate (go2_navigation/cmd_vel_calibrator --calibrate reproduces it).
    DeclareLaunchArgument('linear_gain', default_value='2.44'),
    DeclareLaunchArgument('angular_gain', default_value='1.70'),
]

LIFECYCLE_NODES = [
    'controller_server', 'smoother_server', 'planner_server',
    'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother',
]


def _installed(pkg):
    try:
        get_package_share_directory(pkg)
        return True
    except PackageNotFoundError:
        return False


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    use_sim_time = cfg('use_sim_time').lower() == 'true'
    pkg = get_package_share_directory('go2_navigation')
    params_file = cfg('params_file') or os.path.join(pkg, 'config', 'nav2_params.yaml')
    calibrate = cfg('calibrate_cmd_vel').lower() == 'true'
    smooth = cfg('smooth_cmd_vel').lower() == 'true'
    robot_cmd_vel = cfg('cmd_vel_topic')
    # With calibration or smoothing on, Nav2 publishes to /cmd_vel_nav and the
    # calibrator or the smoother owns the robot's topic. Otherwise Nav2 drives
    # it directly.
    nav_cmd_vel = '/cmd_vel_nav' if (calibrate or smooth) else robot_cmd_vel
    smoothed_out = robot_cmd_vel if smooth else '/cmd_vel_smoothed'

    actions = []
    if cfg('scan').lower() == 'true':
        actions.append(Node(
            package='go2_localization', executable='pointcloud_to_scan',
            name='pointcloud_to_scan', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'cloud_topic': cfg('cloud_topic'),
                         'scan_topic': '/scan'}]))

    # Probe a server this file actually runs. nav2_bringup is only a bundle of
    # launch files, and on Lyrical it is not released at all while every server
    # below is - probing it reported Nav2 missing on a machine that had it.
    if not _installed('nav2_controller'):
        actions.append(LogInfo(msg=(
            'Nav2 is not installed — only the scan converter is running. Install it:\n'
            '  Humble:  sudo apt install -y ros-humble-navigation2 ros-humble-nav2-smac-planner\n'
            '  Lyrical: sudo bash tools/setup_ubuntu26.sh')))
        return actions

    bt_xml = cfg('bt_xml') or os.path.join(pkg, 'behavior_trees', 'navigate_go2.xml')
    common = [{'use_sim_time': use_sim_time}, params_file]

    # nav2_params.yaml plans with Smac 2D, which Lyrical has not released yet.
    # NavFn in A* mode is the closest stock substitute: same grid, same costmap.
    planner_params = common
    with open(params_file) as f:
        wants_smac = 'nav2_smac_planner' in f.read()
    if wants_smac and not _installed('nav2_smac_planner'):
        actions.append(LogInfo(msg='nav2_smac_planner missing — planning with NavFn (A*) instead'))
        planner_params = common + [{'GridBased': {
            'plugin': 'nav2_navfn_planner::NavfnPlanner',
            'use_astar': True, 'allow_unknown': True, 'tolerance': 0.5}}]

    actions += [
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen', parameters=common,
             remappings=[('cmd_vel', nav_cmd_vel)]),
        Node(package='nav2_smoother', executable='smoother_server',
             name='smoother_server', output='screen', parameters=common),
        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', output='screen', parameters=planner_params),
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
                         ('cmd_vel_smoothed', smoothed_out)]),
    ]

    if calibrate and not smooth:
        actions.append(Node(
            package='go2_navigation', executable='cmd_vel_calibrator',
            name='cmd_vel_calibrator', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'input_topic': nav_cmd_vel,
                         'output_topic': robot_cmd_vel,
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
