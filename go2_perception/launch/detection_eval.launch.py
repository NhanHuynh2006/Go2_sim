"""Phase 3.3: run the detector against objects whose true position is known.

    # terminal 1 — the world with detectable objects
    ros2 launch go2_localization go2_gps_sim.launch.py headless:=true rviz:=false \\
        world:=$(ros2 pkg prefix unitree_go2_description)/share/unitree_go2_description/worlds/detection.sdf

    # terminal 2 — detector, 3D lifting, scoring, scene graph
    ros2 launch go2_perception detection_eval.launch.py

The world (`worlds/detection.sdf`) holds three stop signs and two balls at exact
coordinates, which `config/objects_ground_truth.json` records. `detection_eval`
splits each error into range (what depth controls) and lateral (what the box and
the intrinsics control), because a single 3D distance hides which half is wrong.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('model', default_value='yolov8n.pt'),
    DeclareLaunchArgument('image_topic', default_value='/rgb_image'),
    DeclareLaunchArgument('depth_topic', default_value='/d455/depth_image'),
    DeclareLaunchArgument('camera_info_topic', default_value='/d455/camera_info'),
    DeclareLaunchArgument('confidence', default_value='0.25'),
    DeclareLaunchArgument('scene_graph', default_value='true'),
    DeclareLaunchArgument('save_report', default_value='/tmp/go2_detection_eval.json'),
    DeclareLaunchArgument('ground_truth', default_value=''),
]


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    use_sim_time = cfg('use_sim_time').lower() == 'true'
    pkg = get_package_share_directory('go2_perception')
    truth = cfg('ground_truth') or os.path.join(
        pkg, 'config', 'objects_ground_truth.json')

    nodes = [
        Node(package='go2_perception', executable='yolo_detector', name='yolo_detector',
             output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'model': cfg('model'),
                          'image_topic': cfg('image_topic'),
                          'confidence': float(cfg('confidence'))}]),
        Node(package='go2_perception', executable='detection_range',
             name='detection_range', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'depth_topic': cfg('depth_topic'),
                          'camera_info_topic': cfg('camera_info_topic')}]),
        Node(package='go2_perception', executable='detection_eval',
             name='detection_eval', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'ground_truth': truth,
                          'save_path': cfg('save_report')}]),
    ]
    if cfg('scene_graph').lower() == 'true':
        nodes.append(Node(
            package='go2_perception', executable='scene_graph', name='scene_graph',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'save_path': '/tmp/go2_scene_graph.json'}]))
    return nodes


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
