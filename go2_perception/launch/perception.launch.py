"""Phase 3 perception pipeline on the simulated D455.

    ros2 launch go2_perception perception.launch.py                 # noise + range lifting
    ros2 launch go2_perception perception.launch.py yolo:=true      # add the detector
    ros2 launch go2_perception perception.launch.py verify:=true    # one-shot health check

depth_noise is on by default: a pipeline tuned on Gazebo's perfect depth does not
survive contact with a real D455.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('depth_noise', default_value='true'),
    DeclareLaunchArgument('yolo', default_value='false'),
    DeclareLaunchArgument('verify', default_value='false'),
    DeclareLaunchArgument('image_topic', default_value='/d455/image'),
    DeclareLaunchArgument('depth_topic', default_value='/d455/depth_image'),
    DeclareLaunchArgument('camera_info_topic', default_value='/d455/camera_info'),
    DeclareLaunchArgument('model', default_value='yolov8n.pt'),
    DeclareLaunchArgument('max_range', default_value='20.0'),
]


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return cfg(name).lower() == 'true'

    use_sim_time = flag('use_sim_time')
    depth_in = cfg('depth_topic')
    depth_out = '/d455/depth_image_noisy' if flag('depth_noise') else depth_in

    nodes = []
    if flag('depth_noise'):
        nodes.append(Node(
            package='go2_perception', executable='depth_noise', name='depth_noise',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'input_topic': depth_in,
                         'output_topic': depth_out,
                         'max_range': float(cfg('max_range'))}],
        ))

    nodes.append(Node(
        package='go2_perception', executable='detection_range', name='detection_range',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'depth_topic': depth_out,
                     'camera_info_topic': cfg('camera_info_topic')}],
    ))

    if flag('yolo'):
        nodes.append(Node(
            package='go2_perception', executable='yolo_detector', name='yolo_detector',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'image_topic': cfg('image_topic'),
                         'model': cfg('model')}],
        ))

    if flag('verify'):
        nodes.append(Node(
            package='go2_perception', executable='depth_verify', name='depth_verify',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'depth_topic': depth_in,
                         'camera_info_topic': cfg('camera_info_topic'),
                         'expected_far_clip': float(cfg('max_range'))}],
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
