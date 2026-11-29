import os

import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    GroupAction,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    base_frame = "base_link"

    unitree_go2_sim = launch_ros.substitutions.FindPackageShare(
        package="unitree_go2_sim").find("unitree_go2_sim")
    unitree_go2_description = launch_ros.substitutions.FindPackageShare(
        package="unitree_go2_description").find("unitree_go2_description")
    
    joints_config = os.path.join(unitree_go2_sim, "config/joints/joints.yaml")
    ros_control_config = os.path.join(
        unitree_go2_sim, "config/ros_control/ros_control.yaml"
    )
    gait_config = os.path.join(unitree_go2_sim, "config/gait/gait.yaml")
    # GOVOICE_GAIT_YAML: optional full replacement (GoVoice Studio speed levels write one with higher CHAMP limits).
    gait_config = os.environ.get("GOVOICE_GAIT_YAML") or gait_config
    links_config = os.path.join(unitree_go2_sim, "config/links/links.yaml")
    default_model_path = os.path.join(unitree_go2_description, "urdf/unitree_go2_robot.xacro")
    default_world_path = os.path.join(unitree_go2_description, "worlds/default.sdf")

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation (Gazebo) clock if true",
    )
    declare_rviz = DeclareLaunchArgument(
        "rviz", default_value="true", description="Launch rviz"
    )
    declare_robot_name = DeclareLaunchArgument(
        "robot_name", default_value="go2", description="Robot name"
    )
    declare_lite = DeclareLaunchArgument(
        "lite", default_value="false", description="Lite"
    )
    declare_ros_control_file = DeclareLaunchArgument(
        "ros_control_file",
        default_value=ros_control_config,
        description="Ros control config path",
    )
    declare_gazebo_world = DeclareLaunchArgument(
        "world", default_value=default_world_path, description="Gazebo world name"
    )

    declare_gui = DeclareLaunchArgument(
        "gui", default_value="true", description="Use gui"
    )
    declare_headless = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo server only (no GUI). Useful for batch experiments.",
    )
    declare_use_gps = DeclareLaunchArgument(
        "use_gps",
        default_value="false",
        description=(
            "Drop the static map->odom transform so an external global EKF "
            "(go2_localization) can own it."
        ),
    )
    declare_ground_truth = DeclareLaunchArgument(
        "ground_truth",
        default_value="true",
        description="Bridge the Gazebo pose publisher out as /ground_truth/pose_v",
    )
    declare_world_init_x = DeclareLaunchArgument("world_init_x", default_value="0.0")
    declare_world_init_y = DeclareLaunchArgument("world_init_y", default_value="0.0")
    declare_world_init_z = DeclareLaunchArgument("world_init_z", default_value="0.375")
    declare_world_init_heading = DeclareLaunchArgument(
        "world_init_heading", default_value="0.0"
    )
    declare_camera = DeclareLaunchArgument(
        "camera", default_value="d455",
        description="Depth camera on the model: d455 | d435i (front mount) | both | none")
    declare_description_path = DeclareLaunchArgument(
        "unitree_go2_description_path",
        default_value=default_model_path,
        description="Path to the robot description xacro file",
    )
    
    # Description nodes and parameters.
    # ParameterValue(..., value_type=str) is required: launch_ros otherwise tries
    # to parse the xacro output as YAML and rejects the URDF.
    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", LaunchConfiguration("unitree_go2_description_path"),
                     " robot_controllers:=", LaunchConfiguration("ros_control_file"),
                     " camera:=", LaunchConfiguration("camera")]),
            value_type=str,
        )
    }
    robot_urdf = ParameterValue(
        Command(['xacro ', LaunchConfiguration('unitree_go2_description_path'),
                 ' camera:=', LaunchConfiguration('camera')]),
        value_type=str,
    )
    
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": use_sim_time}
        ],
    )
    
    # CHAMP controller nodes
    quadruped_controller_node = Node(
        package="champ_base",
        executable="quadruped_controller_node",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"gazebo": True},
            {"publish_joint_states": True},
            {"publish_joint_control": True},
            {"publish_foot_contacts": True},
            {"joint_controller_topic": "joint_group_effort_controller/joint_trajectory"},
            {"urdf": robot_urdf},
            joints_config,
            links_config,
            gait_config,
            {"hardware_connected": False},
            {"publish_foot_contacts": True},
            {"close_loop_odom": True},
            # 60 Hz, what each command's time_from_start (1/60 s) is written
            # for. At the 200 Hz default the effort controller got a fresh
            # one-point trajectory nearly every cycle, sampled it at t=0 - the
            # current pose - and output zero effort: whenever CHAMP actually
            # reached 200 Hz (light CPU load) the robot sank onto its belly and
            # stayed there. Seen after gz set_pose, and in multi_robot_launch.py.
            {"loop_rate": 60.0},
        ],
        remappings=[("/cmd_vel/smooth", "/cmd_vel")],
    )

    state_estimator_node = Node(
        package="champ_base",
        executable="state_estimation_node",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"orientation_from_imu": True},
            {"urdf": robot_urdf},
            joints_config,
            links_config,
            gait_config,
        ],
    )

    # Body attitude (roll, pitch, height of base_link over its footprint).
    # It does NOT publish TF any more: it estimated the body's full orientation
    # including yaw and put it on base_footprint -> base_link, which under
    # REP-105 must share the robot's heading. That single edge is what made
    # footprint_to_odom_ekf unable to use the IMU, and with it every consumer
    # that reads a pose through TF (FINDINGS F10, F12, F17). The estimate is
    # still published on /odom/local for anyone who wants body attitude.
    base_to_footprint_ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="base_to_footprint_ekf",
        output="screen",
        parameters=[
            {"base_link_frame": base_frame},
            {"use_sim_time": use_sim_time},
            os.path.join(
                get_package_share_directory("champ_base"),
                "config",
                "ekf",
                "base_to_footprint.yaml",
            ),
            # After the file, not before it: later entries win, and the file
            # says publish_tf: true. With both filters publishing, base_link had
            # two parents and every map -> base_link lookup failed.
            {"publish_tf": False},
        ],
        remappings=[("odometry/filtered", "odom/local")],
    )

    footprint_to_odom_ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="footprint_to_odom_ekf",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            # base_link, not base_footprint: robot_localization has to express
            # the IMU in this frame, and imu_link -> base_link is a fully static
            # chain, so the heading survives. Pointed at base_footprint it had to
            # go through the dynamic (yaw-carrying) edge above, every IMU sample
            # was dropped, and leg-odometry velocity was integrated along a
            # heading pinned at zero - /odom walked in a straight line whatever
            # the robot did.
            {"base_link_frame": "base_link"},
            {"odom_frame": "odom"},
            {"world_frame": "odom"},
            {"publish_tf": True},
            {"frequency": 50.0},
            {"two_d_mode": True},
            {"odom0": "odom/raw"},
            {"odom0_config": [False, False, False, False, False, False, True, True, False, False, False, True, False, False, False]},
            {"imu0": "imu/data"},
            {"imu0_config": [False, False, False, False, False, True, False, False, False, False, False, True, False, False, False]},
        ],
        remappings=[("odometry/filtered", "odom")],
    )

    # Go2 static frame connection (map -> odom)
    # Skipped when use_gps:=true — the global EKF of go2_localization publishes
    # map->odom itself and two publishers on the same edge make TF jump.
    base_link_to_footprint_tf_node = Node(
        package='tf2_ros',
        name='base_link_to_base_footprint_tf_node',
        executable='static_transform_publisher',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0', '--y', '0', '--z', '-0.28',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'base_link', '--child-frame-id', 'base_footprint'
        ],
    )

    map_to_odom_tf_node = Node(
        package='tf2_ros',
        name='map_to_odom_tf_node',
        executable='static_transform_publisher',
        condition=UnlessCondition(LaunchConfiguration("use_gps")),
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'map', '--child-frame-id', 'odom'
        ],
    )
    
    # base_footprint -> base_link is published by base_to_footprint_ekf above.
    # A static identity publisher used to run alongside it, and tf2 gives static
    # transforms priority, so the dynamic edge was thrown away: body roll, pitch,
    # yaw and height never reached TF. Everything that reads the robot's pose
    # through TF - slam_toolbox, Nav2's costmaps, any LiDAR odometry with a
    # base_frame - then saw a robot that translates but never turns. Topic-based
    # consumers were unaffected, which is why this survived so long.

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(unitree_go2_sim, "rviz/rviz.rviz")],
        condition=IfCondition(LaunchConfiguration("rviz")),
        # parameters=[{"use_sim_time": use_sim_time}]
    )
    
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    
    # Setup to launch the simulator and Gazebo world
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            # -r starts unpaused, -s runs the server without the GUI (headless batch runs)
            'gz_args': [
                LaunchConfiguration("world"),
                ' -r ',
                PythonExpression(
                    ["'-s' if '", LaunchConfiguration("headless"), "'.lower() == 'true' else ''"]
                ),
            ]
        }.items(),
    )
    
    # Spawn robot in Gazebo Sim
    gazebo_spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', LaunchConfiguration('robot_name'),
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('world_init_x'),
            '-y', LaunchConfiguration('world_init_y'),
            '-z', LaunchConfiguration('world_init_z'),
            '-Y', LaunchConfiguration('world_init_heading')
        ],
    )
    
    # Bridge ROS 2 topics to Gazebo Sim
    gazebo_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gazebo_bridge',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            # Gazebo to ROS
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/imu/data@sensor_msgs/msg/Imu@gz.msgs.IMU',
            '/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState@gz.msgs.Model',
            '/velodyne_points/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked',
            '/unitree_lidar/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked',
            # '/velodyne_points@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            # Gazebo's odometry-publisher plugin gives the *exact* model pose.
            # It used to be bridged onto /odom, where it collided with the
            # footprint_to_odom_ekf output (two publishers, interleaved poses).
            # Renamed to /gazebo/odom: it is ground truth, not an estimate.
            '/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
            '/gps/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
            '/rgb_image@sensor_msgs/msg/Image@gz.msgs.Image',
            # D455 RGBD camera bridges
            '/d455/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/d455/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/d455/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/d455/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            # D435i (camera:=d435i or both); silent otherwise
            '/d435i/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/d435i/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/d435i/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/d435i/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/d435i/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',

            # ROS to Gazebo
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/joint_group_effort_controller/joint_trajectory@trajectory_msgs/msg/JointTrajectory]gz.msgs.JointTrajectory',
        ],
        remappings=[('/odom', '/gazebo/odom')],
    )
    
    # Ground-truth bridge: the gz-sim-pose-publisher-system plugin declared in
    # unitree_go2_gazebo.xacro publishes the exact model pose. Kept on its own
    # topic (never on /tf) so it cannot fight the localization TF tree.
    ground_truth_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ground_truth_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration("ground_truth")),
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            ['/model/', LaunchConfiguration('robot_name'),
             '/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        ],
        remappings=[
            (['/model/', LaunchConfiguration('robot_name'), '/pose'],
             '/ground_truth/pose_v'),
        ],
    )

    # Use spawner nodes directly to handle the configuration step. (load → configure → activate)
    controller_spawner_js = TimerAction(
        period=20.0,  # Wait for Gazebo to fully initialize
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=[
                    "--controller-manager-timeout", "120",  # Longer timeout
                    "joint_states_controller",  # No --inactive flag to ensure full activation
                ],
                parameters=[{"use_sim_time": use_sim_time}],
            )
        ]
    )

    controller_spawner_effort = TimerAction(
        period=30.0,  # Wait 5 seconds after joint_states_controller
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=[
                    "--controller-manager-timeout", "120",  # Longer timeout
                    "joint_group_effort_controller",  # No --inactive flag to ensure full activation
                    # The controller reads its joints from here. Newer
                    # controller_managers (Lyrical) no longer hand the
                    # manager's own file to the controller node, which then
                    # starts with joints=[] and fails to init - robot limp.
                    "--param-file", ros_control_config,
                ],
                parameters=[{"use_sim_time": use_sim_time}],
            )
        ]
    )
    
    # Shell script to manually check controller status 
    controller_status_check = TimerAction(
        period=25.0,  # Check status after controllers should be loaded
        actions=[
            ExecuteProcess(
                cmd=["bash", "-c", "echo 'Checking controller status:' && ros2 control list_controllers"],
                output='screen',
            )
        ]
    )
    
    return LaunchDescription(
        [
            # Launch arguments
            declare_use_sim_time,
            declare_rviz,
            declare_robot_name,
            declare_lite,
            declare_ros_control_file,
            declare_gazebo_world,
            declare_gui,
            declare_world_init_x,
            declare_world_init_y,
            declare_world_init_z,
            declare_world_init_heading,
            declare_description_path,
            declare_camera,
            declare_headless,
            declare_use_gps,
            declare_ground_truth,

            # Gazebo and robot nodes first
            gz_sim,
            robot_state_publisher_node,
            gazebo_spawn_robot,
            gazebo_bridge,
            ground_truth_bridge,
            
            # CHAMP controller nodes
            quadruped_controller_node,
            state_estimator_node,
            
            # EKF nodes for localization
            base_to_footprint_ekf,
            footprint_to_odom_ekf,
            
            # TF publishers for frame connections
            map_to_odom_tf_node,
            base_link_to_footprint_tf_node,
            
            # Controller spawners that handle the complete lifecycle
            controller_spawner_js,
            controller_spawner_effort,
            controller_status_check,
            
            # Visualization (only if rviz flag is set)
            rviz2,
        ]
    )