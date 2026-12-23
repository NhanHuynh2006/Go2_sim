"""The real Go2, localised on its own map, taking goals from RViz.

    # on the robot: the bridge with the LiDAR and the command path on
    bash /tmp/start_hardware_bridge.sh --lidar-rate 5 --allow-motion

    # here: a map made by tools/scan_map.sh (<prefix>.pcd + <prefix>.yaml)
    ros2 launch go2_bringup go2_real.launch.py map:=$HOME/go2_maps/lab

Then in RViz: wait for "localised" in the log (or give a 2D Pose Estimate if
the robot is not where the mapping walk started), and click a 2D Goal Pose.

    bridge ─ /go2/odom, /go2/joint_states, /go2/lidar/points ─▶ here
    map_localizer ─ map -> odom ─▶ twin_tf ─▶ TF map -> odom -> base_link
    pointcloud_to_scan ─ /scan ─▶ costmaps
    map_server ─ /map ─▶ global costmap
    Nav2 ─ /go2/cmd_vel ─▶ bridge ─▶ SportClient.Move (clamped, stops after 0.5 s silence)

Everything runs on ROS domain 1 with the Fast DDS profile the robot's
CycloneDDS 0.10 needs (see twin.launch.py).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# base_link -> utlidar (the L1's sensor frame), measured on the robot: see
# go2_localization/scan_match.py. rpy = -167.3, -8.1, -57.9 deg.
LIDAR_XYZ = ('0.2822', '0.0', '0.0')
LIDAR_QUAT = ('0.87131', '-0.473083', '0.114618', '-0.062234')


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    prefix = os.path.expanduser(cfg('map'))
    for ext in ('.pcd', '.yaml'):
        if not os.path.exists(prefix + ext):
            raise RuntimeError(f'{prefix}{ext} not found - map:= takes the prefix that '
                               'tools/scan_map.sh wrote, e.g. map:=$HOME/go2_maps/lab')
    bringup = get_package_share_directory('go2_bringup')
    nav = get_package_share_directory('go2_navigation')
    real_params = os.path.join(nav, 'config', 'nav2_params_real.yaml')
    no_sim = {'use_sim_time': False}

    # onboard:=true is the normal way to run the real robot: localisation,
    # perception and the controller all run on the Go2's Orin
    # (go2_navigation/go2_auto.launch.py), and this laptop is only the twin.
    onboard = cfg('onboard').lower() == 'true'
    run_here = (lambda name: not onboard and cfg(name).lower() == 'true')
    fused = cfg('fused_odom').lower() == 'true'

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'twin.launch.py')),
            launch_arguments={'domain': cfg('domain'), 'rviz': cfg('rviz'),
                              'dashboard': cfg('dashboard'), 'robot_ip': cfg('robot_ip'),
                              # must match what the robot's localiser uses, or the
                              # twin is drawn offset from where the robot thinks it is
                              'odom_topic': '/go2/odom/fused' if fused else '/go2/odom',
                              }.items()),

        Node(package='tf2_ros', executable='static_transform_publisher',
             name='lidar_extrinsic', output='log',
             arguments=['--x', LIDAR_XYZ[0], '--y', LIDAR_XYZ[1], '--z', LIDAR_XYZ[2],
                        '--qx', LIDAR_QUAT[0], '--qy', LIDAR_QUAT[1],
                        '--qz', LIDAR_QUAT[2], '--qw', LIDAR_QUAT[3],
                        '--frame-id', 'base_link', '--child-frame-id', 'utlidar']),

        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[real_params, no_sim, {'yaml_filename': prefix + '.yaml'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map', output='screen',
             parameters=[no_sim, {'autostart': True, 'node_names': ['map_server']}]),

        # The L1 as a laser scan in base_link for the costmaps. Two cut-offs,
        # both measured on the robot (2026-09-12):
        #  * from 0.75 m out. At 0.5 m every direction reported an obstacle at
        #    exactly 0.50 m - the robot's own legs - and Nav2 would have thought
        #    itself walled in. 0.75 m is also the node's own default.
        #  * from body height up (0 m in base_link, 0.31 m above the floor).
        #    Lower than that, the floor 0.5-1.5 m ahead leaks in whenever the
        #    body pitches a few degrees: 5 deg of pitch lifts the floor 0.13 m at
        #    1.5 m, and it was being marked as an obstacle ring. The Go2 steps
        #    over 16 cm anyway, so nothing it could not cross is being ignored.
    ]
    if run_here('localize'):
        actions.append(Node(
            package='go2_localization', executable='map_localizer', name='map_localizer',
            output='screen',
            parameters=[{'map_pcd': prefix + '.pcd',
                         'init_x': float(cfg('init_x')), 'init_y': float(cfg('init_y')),
                         'init_yaw': float(cfg('init_yaw'))}]))
    if run_here('laser_scan'):
        actions.append(Node(
            package='go2_localization', executable='pointcloud_to_scan',
            name='pointcloud_to_scan', output='screen',
            parameters=[{'cloud_topic': '/go2/lidar/points', 'scan_topic': '/scan',
                         'target_frame': 'base_link', 'min_height': 0.0, 'max_height': 0.8,
                         'range_min': 0.75, 'range_max': 8.0, 'scan_time': 0.2,
                         'stabilize': True, 'gravity_frame': 'odom'}]))
    if run_here('nav'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'navigation.launch.py')),
            launch_arguments={'use_sim_time': 'false', 'params_file': real_params,
                              'scan': 'false', 'calibrate_cmd_vel': 'false',
                              'smooth_cmd_vel': 'true', 'cmd_vel_topic': '/go2/cmd_vel',
                              'startup_delay': '6.0'}.items()))
    return actions


def generate_launch_description():
    fastdds_profile = os.path.join(get_package_share_directory('go2_bringup'),
                                   'config', 'fastdds_go2.xml')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map prefix: <map>.pcd and <map>.yaml'),
        DeclareLaunchArgument('domain', default_value='1'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('nav', default_value='true', description='start Nav2'),
        DeclareLaunchArgument('onboard', default_value='false',
                              description='true: the robot runs go2_auto.launch.py and this '
                                          'laptop only shows the twin (ignores localize, '
                                          'laser_scan and nav)'),
        DeclareLaunchArgument('fused_odom', default_value='true',
                              description='the robot fuses odometry with the EKF; must match '
                                          'go2_auto.launch.py fused_odom'),
        DeclareLaunchArgument('dashboard', default_value='true',
                              description='telemetry window beside RViz'),
        DeclareLaunchArgument('robot_ip', default_value='10.173.122.245',
                              description='pinged by the dashboard for Wi-Fi round-trip time'),
        # Both of these subscribe to the raw L1 cloud. Run them on the robot
        # instead (see docs/RUN.md) and the sweep never crosses the Wi-Fi: at
        # 128 kB a message it is the one stream big enough to congest the link,
        # and a congested link starves /go2/odom, which the gait feels as a
        # stutter. This laptop then only draws the twin.
        DeclareLaunchArgument('localize', default_value='true',
                              description='run map_localizer here (false: it runs on the robot)'),
        DeclareLaunchArgument('laser_scan', default_value='true',
                              description='run pointcloud_to_scan here'),
        DeclareLaunchArgument('init_x', default_value='0.0',
                              description='robot position on the map at start (m); 0,0 = where '
                                          'the mapping walk started'),
        DeclareLaunchArgument('init_y', default_value='0.0'),
        DeclareLaunchArgument('init_yaw', default_value='0.0',
                              description='rad; only a hint, every heading is searched'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain')),
        SetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE', fastdds_profile),
        OpaqueFunction(function=launch_setup),
    ])
