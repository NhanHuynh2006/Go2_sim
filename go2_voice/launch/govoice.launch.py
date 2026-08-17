"""Phase 4: voice command pipeline against the running simulation.

    ros2 launch unitree_go2_sim unitree_go2_launch.py rviz:=true   # terminal 1
    ros2 launch go2_voice govoice.launch.py                        # terminal 2
    ros2 topic pub --once /voice/text std_msgs/String "{data: 'đi thẳng 2 mét'}"

Only /voice/text is needed from the speech recogniser; everything downstream is
plain ROS. The safety layer is the only publisher of /cmd_vel in this pipeline.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('cmd_topic', default_value='/cmd_vel'),
    DeclareLaunchArgument('cloud_topic', default_value='/velodyne_points/points'),
    DeclareLaunchArgument('scan_topic', default_value=''),
    # Below the gait limits (0.3 / 0.25 / 0.5) so the caps still hold on the real robot.
    DeclareLaunchArgument('max_vx', default_value='0.2'),
    DeclareLaunchArgument('max_vy', default_value='0.15'),
    DeclareLaunchArgument('max_wz', default_value='0.35'),
    DeclareLaunchArgument('stop_distance', default_value='0.6'),
    DeclareLaunchArgument('slow_distance', default_value='1.2'),
    DeclareLaunchArgument('require_obstacle_data', default_value='true'),
]


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    use_sim_time = cfg('use_sim_time').lower() == 'true'

    return [
        Node(
            package='go2_voice', executable='intent_parser', name='intent_parser',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'linear_speed': float(cfg('max_vx')),
                'lateral_speed': float(cfg('max_vy')),
                'angular_speed': float(cfg('max_wz')),
            }],
        ),
        Node(
            package='go2_voice', executable='safety_layer', name='safety_layer',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'output_topic': cfg('cmd_topic'),
                'cloud_topics': [cfg('cloud_topic')] if cfg('cloud_topic') else [],
                'scan_topic': cfg('scan_topic'),
                'max_vx': float(cfg('max_vx')),
                'max_vy': float(cfg('max_vy')),
                'max_wz': float(cfg('max_wz')),
                'stop_distance': float(cfg('stop_distance')),
                'slow_distance': float(cfg('slow_distance')),
                'require_obstacle_data': cfg('require_obstacle_data').lower() == 'true',
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
