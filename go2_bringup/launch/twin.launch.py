"""The real Go2 on its map in RViz: where it is, how its legs move, what it sees.

    # on the robot (see go2_bringup/scripts/start_hardware_bridge.sh)
    bash /tmp/start_hardware_bridge.sh

    # here
    ros2 launch go2_bringup twin.launch.py

The bridge puts the robot on ROS domain 1 (the Unitree SDK owns domain 0 on the
robot), so every node started here gets ROS_DOMAIN_ID=1 as well, plus the Fast
DDS profile that stops Lyrical's Fast DDS 3 from sending XTypes type objects:
the robot's CycloneDDS 0.10 dies on them (config/fastdds_go2.xml). Any other
terminal that talks to the robot needs the same two variables.

Without a map loaded in the Unitree app the twin walks on the robot's own
odometry; once the app localises, it snaps onto the app's map and the live scan
appears on top of it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory('unitree_go2_description'),
                              'urdf', 'unitree_go2_robot.xacro')
    share = get_package_share_directory('go2_bringup')
    rviz_file = os.path.join(share, 'rviz', 'twin.rviz')
    fastdds_profile = os.path.join(share, 'config', 'fastdds_go2.xml')
    description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('domain', default_value='1',
                              description='ROS_DOMAIN_ID the hardware bridge publishes on'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('dashboard', default_value='true',
                              description='telemetry window (go2_bringup dashboard)'),
        DeclareLaunchArgument('robot_ip', default_value='10.173.122.245'),
        DeclareLaunchArgument('odom_topic', default_value='/go2/odom/lio',
                              description='odometry twin_tf draws with: the one go2_auto runs on '
                                          '(/go2/odom/lio by default; /go2/odom with lidar_nav:=false)'),
        DeclareLaunchArgument('scene_graph', default_value='true',
                              description='objects YOLO found, kept on the map'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain')),
        SetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE', fastdds_profile),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description}],
             remappings=[('joint_states', '/go2/joint_states')]),

        Node(package='go2_bringup', executable='twin_tf', name='twin_tf', output='screen',
             parameters=[{'odom_topic': LaunchConfiguration('odom_topic')}]),

        Node(package='go2_bringup', executable='dashboard', name='go2_dashboard', output='log',
             parameters=[{'robot_ip': LaunchConfiguration('robot_ip')}],
             condition=IfCondition(LaunchConfiguration('dashboard'))),

        # Runs here, not on the robot: it needs map <- base_link, and that TF is
        # built here by twin_tf. Its input, /go2/detections_3d, is a few hundred
        # bytes per frame.
        # Rebuilds the robot's detections (sent as JSON: Foxy's vision_msgs and
        # Marker do not decode on this release) as this release's own types.
        Node(package='go2_bringup', executable='twin_relay', name='twin_relay', output='log'),

        Node(package='go2_perception', executable='scene_graph', name='scene_graph',
             output='log',
             parameters=[{'detections_topic': '/go2/detections_3d/twin', 'pose_topic': '/odom',
                          'map_frame': 'map',
                          'save_path': os.path.expanduser('~/go2_maps/scene_graph.json')}],
             condition=IfCondition(LaunchConfiguration('scene_graph'))),

        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', rviz_file], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
