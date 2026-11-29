"""Phase 8: several Go2s in one Gazebo world, each with its own stack.

    ros2 launch unitree_go2_sim multi_robot_launch.py robots:=3 headless:=true
    ros2 topic pub /go2_0/cmd_vel geometry_msgs/Twist "{linear: {x: 0.2}}"
    ros2 run tf2_tools view_frames                    # one tree, three subtrees

What had to change upstream for this to be possible at all (the roadmap listed
these as the blockers):

* **Gazebo topics were global.** `velodyne_points`, `imu/data`, `gps/fix`, `d455`
  and `rgb_image` were hard-coded in the xacro, so a second robot would have
  published its sensor data into the first robot's topics. The xacro now takes a
  `robot_ns` argument and prefixes every `<topic>` and every `<gz_frame_id>`;
  with the argument empty, the single-robot names are byte-for-byte unchanged.
* **One controller_manager for everyone.** `gz_ros2_control` now gets
  `<ros><namespace>` from the same argument, so each model runs its own
  controller manager under its own namespace, with its own spawners.
* **TF frames collided.** `robot_state_publisher` publishes with
  `frame_prefix`, which matches the `gz_frame_id` values the sensors stamp, so
  `go2_0/base_link` and `go2_1/base_link` coexist in one tree.

Each robot gets its own CHAMP controller, state estimator and the two EKFs, all
inside its namespace. The world, the clock and the scene are shared.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue

ARGUMENTS = [
    DeclareLaunchArgument('robots', default_value='2',
                          description='how many Go2s to spawn'),
    DeclareLaunchArgument('spacing', default_value='2.5',
                          description='metres between spawn points'),
    DeclareLaunchArgument('world', default_value='urban.sdf'),
    DeclareLaunchArgument('headless', default_value='true'),
    DeclareLaunchArgument('use_sim_time', default_value='true'),
    DeclareLaunchArgument('rviz', default_value='false'),
    # Before this argument every robot carried the D455 (xacro default), which
    # Gazebo rendered but nothing bridged - GPU time for no output. 'none' drops
    # it; d435i gives each robot the front depth camera the real dog wears.
    DeclareLaunchArgument('camera', default_value='none',
                          description='none | d435i | d455 | both, on every robot'),
]


def _delayed(ns, seconds, actions):
    """Run actions after a delay, *inside* the robot's namespace.

    PushRosNamespace applies while launch is visiting the group, and TimerAction
    defers its children until after that visit is over - so a node created inside
    a plain TimerAction lands in the root namespace. Both robots' CHAMP nodes
    ended up as /quadruped_controller_node, fighting over the same topics. The
    namespace has to be pushed again inside the timer.

    Newer launch_ros (Lyrical) does keep the outer namespace inside the timer,
    and a relative push then doubled it: /go2_0/go2_0/quadruped_controller_node,
    listening on /go2_0/go2_0/cmd_vel. An absolute namespace is right on both.
    """
    return TimerAction(period=float(seconds),
                       actions=[GroupAction([PushRosNamespace('/' + ns)] + actions)])


def robot_stack(index, ns, x, y, description_pkg, sim_pkg, use_sim_time, camera='none'):
    """Everything one robot needs, inside its own namespace."""
    xacro_file = os.path.join(description_pkg, 'urdf', 'unitree_go2_robot.xacro')
    controllers = os.path.join(sim_pkg, 'config', 'ros_control', 'ros_control.yaml')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file,
                 ' robot_ns:=', ns,
                 ' camera:=', camera,
                 ' robot_controllers:=', controllers]),
        value_type=str)

    joints = os.path.join(sim_pkg, 'config', 'joints', 'joints.yaml')
    links = os.path.join(sim_pkg, 'config', 'links', 'links.yaml')
    gait = os.path.join(sim_pkg, 'config', 'gait', 'gait.yaml')
    # GOVOICE_GAIT_YAML: optional full replacement (GoVoice Studio speed levels write one with higher CHAMP limits).
    gait = os.environ.get('GOVOICE_GAIT_YAML') or gait

    common = {'use_sim_time': use_sim_time}

    return GroupAction([
        PushRosNamespace(ns),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen',
             parameters=[{**common,
                          'robot_description': robot_description,
                          # matches the gz_frame_id values baked into the model
                          'frame_prefix': f'{ns}/'}]),

        # Spawn from this namespace's own /robot_description.
        _delayed(ns, 3 + 2 * index, [
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', f'/{ns}/robot_description',
                            '-name', ns,
                            '-x', str(x), '-y', str(y),
                            # 0.375 as in unitree_go2_launch.py: dropped from 0.6
                            # on limp legs the robot landed on its back.
                            '-z', '0.375'],
                 parameters=[common]),
        ]),

        # gz -> ROS for this robot only; the model's topics are already prefixed.
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=[
                 f'/{ns}/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
                 f'/{ns}/gps/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
                 f'/{ns}/velodyne_points/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                 f'/{ns}/rgb_image@sensor_msgs/msg/Image[gz.msgs.Image',
                 f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
             ] + ([
                 f'/{ns}/d435i/image@sensor_msgs/msg/Image[gz.msgs.Image',
                 f'/{ns}/d435i/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                 f'/{ns}/d435i/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                 f'/{ns}/d435i/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                 f'/{ns}/d435i/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
             ] if camera in ('d435i', 'both') else []),
             remappings=[(f'/{ns}/odom', f'/{ns}/gazebo/odom')],
             parameters=[common]),

        # spawner, not `ros2 control load_controller`: it waits for the
        # controller manager (with the GUI up, Gazebo can take 20 s+ before the
        # model's gz_ros2_control exists) instead of failing once and leaving
        # the robot limp on the floor.
        # After CHAMP, not before: an effort controller that comes up with no
        # trajectory holds the limp pose the robot landed in, and its gains
        # kicked the robot onto its back about one start in two. With CHAMP
        # already streaming, the first command it follows is the standing pose
        # (the order unitree_go2_launch.py has always used).
        # One spawner per controller: given two names, the spawner applied
        # --param-file to the first only, and the effort controller came up
        # with no PID gains - zero effort, the robot sank onto its belly.
        # And in this order, the order unitree_go2_launch.py uses: the robot
        # whose effort controller happened to win the spawner lock and come up
        # before its joint_state_broadcaster never followed CHAMP at all.
        *[_delayed(ns, t + 2 * index, [
            Node(package='controller_manager', executable='spawner', output='screen',
                 arguments=['--controller-manager-timeout', '120',
                            '-c', f'/{ns}/controller_manager',
                            '--param-file', controllers, name],
                 parameters=[common])])
          for t, name in ((12, 'joint_states_controller'),
                          (18, 'joint_group_effort_controller'))],

        _delayed(ns, 5 + 2 * index, [
            Node(package='champ_base', executable='quadruped_controller_node',
                 output='screen',
                 parameters=[{**common, 'gazebo': True,
                              'publish_joint_states': True,
                              'publish_joint_control': True,
                              'publish_foot_contacts': True,
                              'hardware_connected': False,
                              'close_loop_odom': True,
                              # 60 Hz, the rate each command's time_from_start
                              # (1/60 s) is written for. At the 200 Hz default a
                              # fresh one-point trajectory reached the effort
                              # controller almost every cycle, it sampled each at
                              # t=0 - the current pose - and output zero effort:
                              # the robot lay on its belly (seen on whichever
                              # robot's CHAMP got the CPU to actually run 200 Hz).
                              'loop_rate': 60.0,
                              'joint_controller_topic':
                                  'joint_group_effort_controller/joint_trajectory',
                              'urdf': robot_description},
                             joints, links, gait],
                 remappings=[('cmd_vel/smooth', 'cmd_vel')]),

            Node(package='champ_base', executable='state_estimation_node',
                 output='screen',
                 parameters=[{**common, 'orientation_from_imu': True,
                              'urdf': robot_description},
                             joints, links, gait]),

            # Same two filters, same roles, as unitree_go2_launch.py (FINDINGS
            # F17): attitude only, no TF ...
            Node(package='robot_localization', executable='ekf_node',
                 name='base_to_footprint_ekf', output='screen',
                 parameters=[{**_ekf_file_params('base_to_footprint.yaml'), **common,
                              'base_link_frame': f'{ns}/base_link',
                              'odom_frame': f'{ns}/base_footprint',
                              'world_frame': f'{ns}/base_footprint',
                              'publish_tf': False}],
                 remappings=[('odometry/filtered', 'odom/local')]),

            # ... and odom -> base_link from leg odometry + IMU yaw.
            Node(package='robot_localization', executable='ekf_node',
                 name='footprint_to_odom_ekf', output='screen',
                 parameters=[{**common,
                              'base_link_frame': f'{ns}/base_link',
                              'odom_frame': f'{ns}/odom',
                              'world_frame': f'{ns}/odom',
                              'publish_tf': True, 'frequency': 50.0, 'two_d_mode': True,
                              'odom0': 'odom/raw',
                              'odom0_config': [False] * 6 + [True, True, False,
                                                             False, False, True] + [False] * 3,
                              'imu0': 'imu/data',
                              'imu0_config': [False] * 5 + [True] + [False] * 5
                                             + [True] + [False] * 3}],
                 remappings=[('odometry/filtered', 'odom')]),
        ]),

        Node(package='tf2_ros', executable='static_transform_publisher',
             name='base_link_to_footprint', parameters=[common],
             arguments=['--z', '-0.28', '--frame-id', f'{ns}/base_link',
                        '--child-frame-id', f'{ns}/base_footprint']),
        # One shared map frame; each robot's odom starts where it was spawned.
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_to_odom', parameters=[common],
             arguments=['--x', str(x), '--y', str(y),
                        '--frame-id', 'map', '--child-frame-id', f'{ns}/odom']),
    ])


def _ekf_file_params(name):
    """ros__parameters of a champ_base EKF file, as a dict.

    The files key their parameters by bare node name, which does not match a
    node inside a namespace, so they cannot be passed as parameter files here.
    """
    import yaml
    path = os.path.join(get_package_share_directory('champ_base'), 'config', 'ekf', name)
    with open(path) as f:
        doc = yaml.safe_load(f)
    return next(iter(doc.values()))['ros__parameters']


def launch_setup(context, *_args, **_kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    n = int(cfg('robots'))
    spacing = float(cfg('spacing'))
    use_sim_time = cfg('use_sim_time').lower() == 'true'
    description_pkg = get_package_share_directory('unitree_go2_description')
    sim_pkg = get_package_share_directory('unitree_go2_sim')

    world = cfg('world')
    if not os.path.isabs(world):
        world = os.path.join(description_pkg, 'worlds', world)

    gz_args = f'-r -v 3 {world}'
    if cfg('headless').lower() == 'true':
        gz_args = f'-s {gz_args}'

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'),
    ]

    # Spawn on a line, far enough apart that the gait does not knock the
    # neighbour over while the controllers are still starting.
    for i in range(n):
        actions.append(robot_stack(i, f'go2_{i}', 0.0, i * spacing,
                                   description_pkg, sim_pkg, use_sim_time,
                                   camera=cfg('camera')))
    return actions


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
