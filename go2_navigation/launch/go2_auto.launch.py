#!/usr/bin/env python3
"""Localisation and the tour controller, running ON the Go2.

    ros2 launch go2_navigation go2_auto.launch.py map:=$HOME/go2_maps/lab

Everything in the control loop lives on the robot. That is not a preference:
one L1 sweep is 128 kB, and subscribing to it from a laptop over Wi-Fi
saturates the link, which starves /go2/odom until the bridge's 0.5 s command
timeout stops the robot -- felt by anyone watching as a stuttering gait. Here
the sweep never leaves the machine that produced it, and the operator's RViz
receives only the twin: TF, the route, the trail, the trajectory being driven.

The two nodes are separate processes on purpose. CPython holds one interpreter
lock, so putting them in one process (threads, or a MultiThreadedExecutor)
would serialise them however many callback groups they were given; as separate
nodes the scheduler puts them on separate cores. Measured on the robot: the
bridge takes 34 % of one core and the localiser 21 %, of six.

The controller waits for the localiser to converge before it moves. Following a
route on a pose that has not settled sends the robot off after a carrot metres
from where it actually is -- it did exactly that, and ended 14 m off the line.
Rather than a fixed sleep, the controller refuses to drive while map_localizer
reports a weak match through the pose covariance, so it simply stands still
until the map fix is good.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    prefix = os.path.expanduser(cfg('map'))
    route = os.path.expanduser(cfg('route')) or (prefix + '_route.txt')
    perception = cfg('perception').lower() in ('1', 'true', 'yes', 'on')
    lidar_nav = cfg('lidar_nav').lower() in ('1', 'true', 'yes', 'on')
    # The localiser, the controller, the terrain map and the twin must all read
    # the SAME odometry: map->odom only means anything composed with the odom it
    # was computed against.
    #   lidar_nav (default): KISS-ICP LiDAR odometry carried by the legs
    #   otherwise: the EKF (fused_odom:=true) or the raw leg odometry
    fused = perception and cfg('fused_odom').lower() in ('1', 'true', 'yes', 'on')
    if lidar_nav:
        odom = '/go2/odom/lio'
    else:
        odom = '/go2/odom/fused' if fused else '/go2/odom'
    merged = (perception and cfg('merged_lidar').lower() in ('1', 'true', 'yes', 'on')
              and os.path.exists(os.path.expanduser('~/go2_maps/ouster_extrinsic.txt')))
    cloud_topic = '/go2/lidar/merged' if merged else '/go2/lidar/points'

    # The planner never talks to the bridge directly: cmd_smoother sits between
    # them and keeps a steady, acceleration-limited stream (see its docstring).
    out_topic = cfg('cmd_topic')
    raw_topic = out_topic + '_raw'

    actions = []
    if perception:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('go2_perception'), 'launch',
                'go2_onboard.launch.py')),
            launch_arguments={'camera': cfg('camera'), 'detector': cfg('detector'),
                              'ekf': 'true' if (fused and not lidar_nav) else 'false'}.items()))

    if cfg('record').lower() in ('1', 'true', 'yes', 'on'):
        # Every run leaves a small bag behind: what the planner asked for, what
        # went to the robot, what the odometries and the localiser said, and the
        # tour's own status. A few hundred kB a minute; no clouds.
        import time
        out = os.path.expanduser('~/runs/tour_%s' % time.strftime('%Y%m%d_%H%M%S'))
        os.makedirs(os.path.dirname(out), exist_ok=True)
        actions.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', out,
                 raw_topic, out_topic, odom, '/go2/odom', '/go2/tour/status', '/go2/tour/plan',
                 '/go2/tour/carrot_point', '/go2/localization/map_odom',
                 '/go2/localization/status', '/go2/localization/health', '/go2/terrain/status',
                 '/go2/odom/lio/status', '/go2/odom/lidar_scan', '/go2/cmd_smoother/status',
                 '/go2/imu/data',
                 '/go2/status'],
            output='log'))

    if lidar_nav:
        actions += [
            Node(package='go2_localization', executable='lidar_odometry',
                 name='lidar_odometry', output='screen', respawn=True, respawn_delay=2.0,
                 parameters=[{'cloud_topic': cloud_topic}]),
            # a separate process: KISS-ICP holds the interpreter lock while it
            # registers, and the full-rate odometry must not wait behind it
            Node(package='go2_localization', executable='odom_carrier',
                 name='odom_carrier', output='screen', respawn=True, respawn_delay=1.0),
            Node(package='go2_localization', executable='map_localizer3d',
                 name='map_localizer', output='screen', respawn=True, respawn_delay=2.0,
                 parameters=[{'map_pcd': prefix + '.pcd',
                              'odom_topic': odom,
                              'cloud_topic': cloud_topic,
                              'init_x': float(cfg('init_x')),
                              'init_y': float(cfg('init_y')),
                              'init_yaw': float(cfg('init_yaw'))}]),
            Node(package='go2_navigation', executable='terrain_map',
                 name='terrain_map', output='screen', respawn=True, respawn_delay=2.0,
                 parameters=[{'cloud_topic': cloud_topic, 'odom_topic': odom}]),
        ]
    else:
        actions.append(
            Node(package='go2_localization', executable='map_localizer',
                 name='map_localizer', output='screen', respawn=True,
                 respawn_delay=2.0,
                 parameters=[{'map_pcd': prefix + '.pcd',
                              'odom_topic': odom,
                              'cloud_topic': cloud_topic,
                              'cloud_in_base_link': merged,
                              'init_x': float(cfg('init_x')),
                              'init_y': float(cfg('init_y')),
                              'init_yaw': float(cfg('init_yaw'))}]))

    return actions + [
        Node(package='go2_navigation', executable='cmd_smoother',
             name='cmd_smoother', output='screen', respawn=True, respawn_delay=1.0,
             parameters=[{'input_topic': raw_topic, 'output_topic': out_topic,
                          'max_velocity': [float(cfg('max_speed')), 0.3, 0.8]}]),

        Node(package='go2_navigation', executable='tour_driver',
             name='tour_driver', output='screen', respawn=False,
             parameters=[{'route': route,
                          'map': prefix,
                          'cmd_topic': raw_topic,
                          'odom_topic': odom,
                          'max_speed': float(cfg('max_speed')),
                          'samples': int(cfg('samples')),
                          'start_index': int(cfg('start_index'))}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        # One BLAS thread per process. Every node here does numpy on small
        # arrays, and OpenBLAS's worker threads spin while they wait: measured
        # on the Orin, odom_carrier -- a 4x4 multiply and an SVD per message --
        # used 177 % CPU, and the whole stack pushed the load average to 13 on
        # six cores. KISS-ICP's own threads (TBB) are unaffected.
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        SetEnvironmentVariable('OMP_NUM_THREADS', '1'),
        SetEnvironmentVariable('MKL_NUM_THREADS', '1'),
        DeclareLaunchArgument('map', description='map prefix: <map>.pcd, .pgm, .yaml'),
        DeclareLaunchArgument('route', default_value='',
                              description='route file (default <map>_route.txt)'),
        DeclareLaunchArgument('init_x', default_value='0.0',
                              description='roughly where the robot is on the map; '
                                          'the heading is searched, not trusted'),
        DeclareLaunchArgument('init_y', default_value='0.0'),
        DeclareLaunchArgument('init_yaw', default_value='0.0'),
        # Needs the bridge started with --max-vx 1.0 (it clamps to that).
        DeclareLaunchArgument('max_speed', default_value='0.8'),
        # MPPI rollouts per cycle. Raising it was measured and does not help
        # (tools/tune_mppi.py); the GPU is used to keep this off the CPU, not
        # to run more of it.
        DeclareLaunchArgument('samples', default_value='800'),
        DeclareLaunchArgument('start_index', default_value='-1',
                              description='-1: start at the nearest route point'),
        # Point this somewhere harmless to exercise the whole stack without the
        # robot moving: the bridge only drives on /go2/cmd_vel.
        DeclareLaunchArgument('cmd_topic', default_value='/go2/cmd_vel',
                              description='set to /go2/cmd_vel_dryrun for a dry run'),
        DeclareLaunchArgument('perception', default_value='true',
                              description='camera, detector, EKF and monitors on this robot'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('detector', default_value='true'),
        # Raw odometry for control. Measured 2026-09-16 on the 154 m yard walk
        # against the LiDAR SLAM trajectory: /go2/odom drifted 1.9 deg/min in
        # heading (max 9 deg), the EKF with the de-biased body and Ouster gyros
        # 2.5 deg/min (max 12.6 deg). The bias is gone standing still, but while
        # walking the gait's roll and pitch rates leak into yaw through any
        # mount error, and Unitree's odometry already fuses its own IMU well.
        # The EKF stays available with fused_odom:=true; the twin must match.
        DeclareLaunchArgument('fused_odom', default_value='false'),
        DeclareLaunchArgument('lidar_nav', default_value='true',
                              description='LiDAR odometry + 3-D map localisation + terrain map '
                                          '(false: the 2-D localiser on leg/EKF odometry)'),
        DeclareLaunchArgument('record', default_value='true',
                              description='bag the commands, odometry and status to ~/runs'),
        DeclareLaunchArgument('merged_lidar', default_value='true',
                              description='localise on L1 + Ouster (needs ouster_extrinsic.txt)'),
        OpaqueFunction(function=nodes),
    ])
