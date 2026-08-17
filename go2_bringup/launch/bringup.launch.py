"""One bringup, two backends.

    ros2 launch go2_bringup bringup.launch.py sim:=true                 # Gazebo
    ros2 launch go2_bringup bringup.launch.py sim:=false backend:=go2_ros2_sdk

Optional stacks, identical either way:

    localization:=true   GPS/IMU/leg-odom fusion (Phase 1)
    perception:=true     depth noise + detection-to-3D (Phase 3)
    voice:=true          Vietnamese command pipeline (Phase 4)
    navigation:=true     Nav2 (Phase 5, needs Nav2 installed)

With sim:=false this launch does not start the robot driver — that is the
vendor's launch file, and which one is right depends on the transport. Start it
yourself, then run this with the matching backend so the adapter maps the topics.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('sim', default_value='true'),
    DeclareLaunchArgument('backend', default_value='',
                          description='interfaces.yaml backend; defaults to sim/go2_ros2_sdk'),
    DeclareLaunchArgument('rviz', default_value='false'),
    DeclareLaunchArgument('headless', default_value='false'),
    DeclareLaunchArgument('localization', default_value='true'),
    DeclareLaunchArgument('perception', default_value='false'),
    DeclareLaunchArgument('voice', default_value='false'),
    DeclareLaunchArgument('navigation', default_value='false'),
    DeclareLaunchArgument('use_sim_time', default_value=''),
]


def _include(pkg, launch_file, args):
    try:
        share = get_package_share_directory(pkg)
    except PackageNotFoundError:
        return LogInfo(msg=f'{pkg} is not built — skipping {launch_file}')
    # Scoped: an unscoped include leaks its launch_arguments into the parent
    # context, where the next include would silently pick them up.
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', launch_file)),
        launch_arguments=args.items(),
    )])


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return cfg(name).lower() == 'true'

    sim = flag('sim')
    backend = cfg('backend') or ('sim' if sim else 'go2_ros2_sdk')
    use_sim_time = cfg('use_sim_time') or ('true' if sim else 'false')

    actions = [LogInfo(msg=f'bringup: backend={backend}, use_sim_time={use_sim_time}')]

    if sim:
        actions.append(_include('unitree_go2_sim', 'unitree_go2_launch.py', {
            'use_sim_time': use_sim_time,
            'rviz': cfg('rviz'),
            'headless': cfg('headless'),
            # The global EKF owns map->odom whenever localization is on.
            'use_gps': 'true' if flag('localization') else 'false',
            'ground_truth': 'true',
        }))
    else:
        actions.append(LogInfo(msg=(
            'sim:=false — start the vendor driver yourself, e.g.\n'
            '  ros2 launch go2_robot_sdk robot.launch.py     (go2_ros2_sdk)\n'
            'this launch only adapts its topics to the canonical names')))

    actions.append(Node(
        package='go2_bringup', executable='topic_adapter', name='topic_adapter',
        output='screen',
        parameters=[{'backend': backend, 'use_sim_time': use_sim_time == 'true'}],
    ))

    if flag('localization'):
        actions.append(_include('go2_localization', 'gps_localization.launch.py', {
            'use_sim_time': use_sim_time,
            # Ground truth only exists in simulation.
            'ground_truth': 'true' if sim else 'false',
        }))
    if flag('perception'):
        actions.append(_include('go2_perception', 'perception.launch.py',
                                {'use_sim_time': use_sim_time}))
    if flag('voice'):
        actions.append(_include('go2_voice', 'govoice.launch.py',
                                {'use_sim_time': use_sim_time}))
    if flag('navigation'):
        actions.append(_include('go2_navigation', 'navigation.launch.py',
                                {'use_sim_time': use_sim_time}))

    return actions


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
