#!/usr/bin/env python3
"""Everything the Go2 perceives, fused on the robot's own Orin.

    ros2 launch go2_perception go2_onboard.launch.py

    RealSense D435i ─ colour ─▶ YOLO11n (TensorRT, GPU) ─▶ detection_range ─▶ /go2/detections_3d
                     ├ depth ──▶ obstacle band in base_link ─────────────────▶ /go2/camera/obstacles
                     └ IMU ────┐
    Go2 IMU ───────────────────┼─▶ EKF (robot_localization) ─────────────────▶ /go2/odom/fused
    Go2 LiDAR-inertial odom ───┘
    L1 LiDAR ──────────────────────▶ viz_relay (for the twin only) ──────────▶ /go2/lidar/points_viz
    tegrastats, Wi-Fi, topic rates ─▶ system_monitor ─────────────────────────▶ /go2/system

The planner (go2_navigation tour_driver) fuses the obstacle sources itself:
LiDAR sweeps, Unitree's terrain map, the camera's depth band, and a ring round
every person the detector finds.

Every node runs as its own process. CPython holds one lock per interpreter, so
putting these in one process -- threads, or a multi-threaded executor -- would
serialise them; as separate processes they get separate cores. The detector
runs on the GPU; the rest are light.

Nothing here subscribes to anything across Wi-Fi, and nothing heavy is sent
across it: see docs/RUN.md 6.4 for what happened when that rule was broken.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    def on(name):
        return cfg(name).lower() in ('1', 'true', 'yes', 'on')

    extrinsic = os.path.expanduser(cfg('extrinsic_file'))
    actions = []

    if on('camera'):
        actions.append(Node(
            package='go2_perception', executable='realsense_node', name='realsense_node',
            output='screen', respawn=True, respawn_delay=3.0,
            parameters=[{'extrinsic_file': extrinsic}]))

    if on('camera') and on('detector'):
        actions.append(Node(
            package='go2_perception', executable='yolo_detector', name='yolo_detector',
            output='screen', respawn=True, respawn_delay=5.0,
            parameters=[{'model': os.path.expanduser(cfg('model')),
                         'image_topic': '/go2/camera/color/image_raw',
                         'output_topic': '/go2/detections',
                         'preview_topic': '/go2/camera/detections/image/compressed',
                         'confidence': 0.45,
                         'max_rate': 15.0,
                         # The whole 640 px frame at JPEG 80, five times a
                         # second: 424 px at quality 60 looked blurred in the
                         # twin, and this costs about the same Wi-Fi (~300 kB/s)
                         # as the small one did at 10 Hz. Control never uses it.
                         'preview_rate': 5.0,
                         'preview_width': 640,
                         'preview_quality': 80}]))
        actions.append(Node(
            package='go2_perception', executable='detection_range', name='detection_range',
            output='screen', respawn=True, respawn_delay=3.0,
            parameters=[{'detections_topic': '/go2/detections',
                         'depth_topic': '/go2/camera/aligned_depth/image_raw',
                         'camera_info_topic': '/go2/camera/color/camera_info',
                         'output_topic': '/go2/detections_3d',
                         'target_frame': 'base_link',
                         'extrinsic_file': extrinsic}]))

    if on('ouster'):
        # Ouster OS1 on the Go2's LAN, configured to send to this Orin
        # (RUN.md 6.6). Give it its own power converter: from the robot's shared
        # supply it knocked the Orin's SSD off PCIe.
        actions.append(Node(
            package='go2_perception', executable='ouster_node', name='ouster_node',
            output='screen', respawn=True, respawn_delay=3.0,
            parameters=[{'sensor_ip': cfg('ouster_ip')}]))
        # L1 + Ouster in base_link, for localisation and mapping. Merges only
        # the L1 until lidar_calibrate has written the Ouster's mount.
        actions.append(Node(
            package='go2_perception', executable='lidar_merge', name='lidar_merge',
            output='screen', respawn=True, respawn_delay=3.0))

    if on('ekf'):
        ekf = os.path.join(get_package_share_directory('go2_localization'),
                           'config', 'ekf_real.yaml')
        # Every gyro, de-biased and rotated into base_link, for the EKF to
        # fuse: the raw ones are offset and drift the heading (see imu_bias).
        actions.append(Node(
            package='go2_perception', executable='imu_bias', name='imu_bias',
            output='screen', respawn=True, respawn_delay=3.0,
            parameters=[{'camera_extrinsic': extrinsic}]))
        # The Go2 IMU's frame. robot_localization will not use an IMU it cannot
        # transform into base_link; the IMU sits in the body with body axes.
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher', name='imu_mount',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'imu_link']))
        actions.append(Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            output='screen', respawn=True, respawn_delay=2.0,
            parameters=[ekf],
            remappings=[('odometry/filtered', '/go2/odom/fused')]))

    if on('monitor'):
        actions.append(Node(package='go2_perception', executable='system_monitor',
                            name='system_monitor', output='log', respawn=True))
        actions.append(Node(package='go2_perception', executable='viz_relay',
                            name='viz_relay', output='log', respawn=True))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='true',
                              description='RealSense driver (needs pyrealsense2 on the robot)'),
        DeclareLaunchArgument('detector', default_value='true',
                              description='YOLO + 3D lifting (needs ultralytics)'),
        DeclareLaunchArgument('ouster', default_value='true',
                              description='Ouster OS1 driver (ouster_node)'),
        DeclareLaunchArgument('ouster_ip', default_value='192.168.123.40'),
        DeclareLaunchArgument('ekf', default_value='true',
                              description='fuse odometry + both IMUs into /go2/odom/fused'),
        DeclareLaunchArgument('monitor', default_value='true',
                              description='system_monitor and viz_relay for the twin'),
        DeclareLaunchArgument('model', default_value='~/go2_models/yolo11n.engine',
                              description='TensorRT engine built on this Orin, or a .pt'),
        DeclareLaunchArgument('extrinsic_file',
                              default_value='~/go2_maps/camera_extrinsic.txt',
                              description='camera mount, written by camera_calibrate'),
        OpaqueFunction(function=nodes),
    ])
