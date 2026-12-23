"""Go2 in a small flat, ready to be talked to by GoVoice.

    ros2 launch go2_voice voice_sim.launch.py                # one robot: /cmd_vel, /body_pose
    ros2 launch go2_voice voice_sim.launch.py robots:=2      # /go2_0/..., /go2_1/...

then, in a second terminal, the assistant itself (~/Documents/Go2_assitant):

    python3 run_sim.py --voice          # it finds the robots on its own

The world (voice_house.sdf) has the furniture GoVoice's location words refer to
- cửa, cửa sổ, bàn, ghế, bếp, chỗ sạc, góc phòng, phòng khách - at the
coordinates listed in Go2_assitant/waypoints_sim.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('robots', default_value='1', description='1 or more Go2s'),
    DeclareLaunchArgument('world', default_value='voice_house.sdf'),
    DeclareLaunchArgument('headless', default_value='false'),
    DeclareLaunchArgument('rviz', default_value='true'),     # RViz GoVoice (voice_sim.rviz)
    DeclareLaunchArgument('spacing', default_value='1.5',
                          description='metres between robots (multi-robot only)'),
    # The whole sim lives on this laptop. With discovery over the Wi-Fi subnet
    # a DHCP renewal mid-run ("Network is unreachable") cut every node off from
    # every other one - the assistant then found no robot. run_sim.py uses the
    # same setting.
    DeclareLaunchArgument('localhost', default_value='true'),
    # The D435i the real dog wears on its front mount; run_sim.py fuses its depth
    # with the LiDAR for obstacle avoidance. camera:=none to save GPU.
    DeclareLaunchArgument('camera', default_value='d435i'),
    # CycloneDDS, nhu tren Go2 that. Voi Fast DDS mac dinh, ros_gz_bridge ngung gui tin
    # lon (LiDAR, depth) cho tien trinh moi sau vai lan tien trinh khac bi tat ngang
    # (do: 0 Hz cho toi khi khoi dong lai sim). run_sim.py dat cung RMW.
    DeclareLaunchArgument('rmw', default_value='rmw_cyclonedds_cpp'),
]


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    sim = get_package_share_directory('unitree_go2_sim')
    world = cfg('world')
    if not os.path.isabs(world):
        world = os.path.join(get_package_share_directory('unitree_go2_description'),
                             'worlds', world)

    env = [SetEnvironmentVariable('RMW_IMPLEMENTATION', cfg('rmw'))] if cfg('rmw') else []
    if cfg('localhost').lower() == 'true':
        env += [SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
                SetEnvironmentVariable('GZ_IP', '127.0.0.1')]

    # RViz rieng cho GoVoice: ban do robot tu ve, duong di, nguoi dang theo doi, do vat
    # (run_sim.py phat /govoice/map, /govoice/markers, <ns>/govoice/path)
    rviz = []
    if cfg('rviz').lower() == 'true':
        rviz = [Node(package='rviz2', executable='rviz2', name='govoice_rviz', output='log',
                     arguments=['-d', os.path.join(get_package_share_directory('go2_voice'),
                                                   'rviz', 'voice_sim.rviz')])]

    if int(cfg('robots')) <= 1:
        return env + rviz + [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sim, 'launch', 'unitree_go2_launch.py')),
            launch_arguments={'world': world, 'headless': cfg('headless'),
                              'rviz': 'false', 'camera': cfg('camera')}.items())]

    return env + rviz + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim, 'launch', 'multi_robot_launch.py')),
        launch_arguments={'robots': cfg('robots'), 'world': world,
                          'headless': cfg('headless'), 'spacing': cfg('spacing'),
                          'rviz': 'false', 'camera': cfg('camera')}.items())]


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
