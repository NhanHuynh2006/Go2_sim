# Unitree Go2 ROS2

<p align="center">
  <img src="https://oss-global-cdn.unitree.com/static/c487f93e06954100a44fac4442b94d94_288x238.png" alt="Unitree Go2" />
</p>

## Overview

This package provides a complete ROS 2 Jazzy integration for the Unitree Go2 quadrupedal robot using the CHAMP controller framework. It includes custom configuration packages and robot description models specifically adapted for ROS 2, enabling simulation, control, and autonomous operation capabilities.

## About Unitree Go2

The Go2 is a quadrupedal robot manufactured by Unitree Robotics, designed for both research and commercial applications. It features powerful actuators, advanced sensor integration, and a robust mechanical design capable of navigating various terrains.

## About CHAMP Controller

CHAMP (Coupled Hybrid Automata for Mobile Platforms) is an open-source development framework designed for quadrupedal robots. It provides a hierarchical control system that combines pattern modulation and impedance control techniques for efficient locomotion.

![CHAMP Controller](https://raw.githubusercontent.com/chvmp/champ/master/docs/images/robots.gif)

## Features

- ✅ ROS 2 Humble integration (developed and measured on Humble + Gazebo Harmonic)
- ✅ URDF model adapted to ROS 2 control framework
- ✅ Gazebo Harmonic simulation support
- ✅ Teleoperation using keyboard
- ✅ RVIZ visualization
- ✅ Integrated gait control and configuration
- ✅ Simulated sensors:
  - ✅ IMU
  - ✅ 2D LiDAR (Hokuyo)
  - ✅ 3D LiDAR (Velodyne)
  - ✅ 3D LiDAR (4D Lidar L1) (need some imporvments)
  - ✅ Mono Camera
  - ✅ Depth Camera (Intel D455 — `realsense_d455.xacro`, verified: 640×480, HFOV 85°, 0.1–20 m)
  - ✅ GPS (NavSat — u-blox class, 0.5 m horizontal / 0.8 m vertical)
- ✅ Point cloud visualization in RVIZ
- ✅ Multiple sensor configurations available
- ✅ GPS/IMU/leg-odometry fusion in the `map` frame + trajectory evaluation (`go2_localization`)
- ✅ 2D SLAM with `slam_toolbox` — measured 0.086 m ATE, 0.55° yaw over a 15 m walk
- ✅ 3D LiDAR odometry: FAST-LIO2 (0.022 m ATE) and KISS-ICP (0.183 m), both fed by
  `cloud_timestamper`, which adds the per-point `time` field Gazebo omits and drops
  the ~48 % of points it leaves at inf/NaN
- ✅ Nav2 tuned for this gait + GPS waypoint following (`go2_navigation`) — 4/4 goals
  reached, 0.30–0.58 m final error
- ✅ Detection scored against known object positions (`go2_perception`): range error
  −0.08…−0.13 m at 3.5 m, lateral 0.27–0.36 m
- ✅ Persistent scene graph and a posed-image dataset exporter for 3D Gaussian Splatting
- ✅ Several robots in one world, each namespaced (`multi_robot_launch.py`)
- ✅ Voice-command pipeline with a safety layer (`go2_voice`)
- ✅ One bringup for simulation and the real robot (`go2_bringup`)

Every number above is reproducible with the tools in this repository; how each was
measured, and the defects found on the way, are in [docs/](docs/) —
[EXPERIMENTS.md](docs/EXPERIMENTS.md) for the results, [FINDINGS.md](docs/FINDINGS.md)
for what was broken, [STACK.md](docs/STACK.md) for how to run any of it.

## System Requirements

- Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Sim Harmonic (upstream target), **or**
- Ubuntu 22.04 + ROS 2 Humble + Gazebo Harmonic via `ros-humble-ros-gzharmonic`
  (what this fork is developed and tested on — replace `jazzy` with `humble` in
  the commands below). That binary is non-official; pin it with
  `sudo apt-mark hold ros-humble-ros-gzharmonic*` so an `apt upgrade` cannot
  break the simulation.

## Installation

### 1. Install ROS 2 Dependencies

```bash
sudo apt update
sudo apt install ros-jazzy-gazebo-ros2-control
sudo apt install ros-jazzy-xacro
sudo apt install ros-jazzy-robot-localization
sudo apt install ros-jazzy-ros2-controllers
sudo apt install ros-jazzy-ros2-control
sudo apt install ros-jazzy-velodyne
sudo apt install ros-jazzy-velodyne-description
```

### 2. Clone and Install CHAMP Controller and Go2 Simulation Packages

```bash
cd ~/ros2_ws/src
git clone https://github.com/khaledgabr77/unitree_go2_ros2
```

### 3. Install Dependencies

```bash
cd ~/ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### 4. Build the Workspace

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

## Usage

### Gazebo Simulation

Launch the Gazebo simulation:

```bash
ros2 launch unitree_go2_sim unitree_go2_launch.py
```

![Unitree Go2 Simulation](docs/unitree_go2_sim.png)

[Watch Demo on YouTube](https://youtu.be/NUu7TaZhaQM)

### RVIZ Visualization

The package now includes both `Velodyne 3D LiDAR` and `4D Lidar L1` sensors. You can visualize the point cloud data in RVIZ:

Launch Gazebo with RVIZ:

```bash
ros2 launch unitree_go2_sim unitree_go2_launch.py rviz:=true
```

![RVIZ Visualization](docs/unitree_go2_vis.png)

**Velodyne Lidar and 4D Lidar L1**

![Velodyne Lidar and 4D Lidar L1](docs/1.png)

**Velodyne Lidar Beams**

![Velodyne Lidar Beams](docs/2.png)

**4D Lidar L1 Beams**

![4D Lidar L1 Beams](docs/3.png)

**Velodyne Lidar and 4D Lidar L1 Beams**

![Velodyne Lidar and 4D Lidar L1 Beams](docs/4.png)

**Mono Camera**

![Mono Camera](docs/camera.png)

### Teleoperation

Control the robot using keyboard:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### GPS Simulation

The robot includes a simulated GPS (NavSat) sensor mounted on top of the trunk, publishing at 10 Hz on `/gps/fix` as `sensor_msgs/msg/NavSatFix`.

The sensor models standard u-blox-level accuracy:

| Axis | Noise (std dev) | Equivalent variance |
|------|----------------|---------------------|
| Horizontal (lat/lon) | 0.5 m | 0.25 m² |
| Vertical (altitude) | 0.8 m | 0.64 m² |

**Verify it is working:**

```bash
ros2 topic echo /gps/fix
```

**Setting the geographic origin:**

The world's GPS origin is defined in `unitree_go2_description/worlds/default.sdf` under `<spherical_coordinates>`. Edit `latitude_deg`, `longitude_deg`, and `elevation` to match your actual test site before running navigation experiments:

```xml
<spherical_coordinates>
  <surface_model>EARTH_WGS84</surface_model>
  <world_frame_orientation>ENU</world_frame_orientation>
  <latitude_deg>YOUR_LAT</latitude_deg>
  <longitude_deg>YOUR_LON</longitude_deg>
  <elevation>YOUR_ALT_METERS</elevation>
  <heading_deg>0</heading_deg>
</spherical_coordinates>
```

> **Units warning:** `gz-sensors` applies the NavSat *horizontal* position noise to
> latitude/longitude **in degrees**, not metres. The SDF therefore declares
> `4.4915e-6` (= 0.5 m / 111320 m·deg⁻¹); the vertical noise really is in metres.
> Before this was corrected the sensor was ~55 km off — see
> [docs/FINDINGS.md](docs/FINDINGS.md).

> **Note:** The `position_covariance` field in the bridged message is all-zeros
> (`COVARIANCE_TYPE_UNKNOWN`) because the Gazebo→ROS bridge does not carry
> covariance. `go2_localization`'s `gps_covariance_relay` republishes the fix on
> `/gps/fix_cov` with the matching diagonal covariance (and can inject extra noise
> or drop the signal for experiments).

## Tuning Gait Parameters

The gait configuration for the robot is found in `unitree_go2_sim/config/gait/gait.yaml`. You can modify the following parameters:

| Parameter | Description |
|-----------|-------------|
| Knee Orientation | How the knees should be bent (.>> .>< .<< .<>) |
| Max Linear Velocity X | Maximum forward/reverse speed (m/s) |
| Max Linear Velocity Y | Maximum sideways speed (m/s) |
| Max Angular Velocity Z | Maximum rotational speed (rad/s) |
| Stance Duration | How long each leg spends on the ground while walking |
| Leg Swing Height | Trajectory height during swing phase (m) |
| Leg Stance Height | Trajectory depth during stance phase (m) |
| Robot Walking Height | Distance from hip to ground while walking (m) |
| CoM X Translation | Offset to compensate for weight distribution |
| Odometry Scaler | Multiplier to calculated velocities for dead reckoning |

![Velodyne Lidar and 4D Lidar L1](docs/image.png)

## Project Structure

- `champ/`: Core controllers and state estimation for CHAMP
- `unitree_go2_description/`: URDF models, meshes, and world files
- `unitree_go2_sim/`: Simulation launch files and configuration
- `go2_localization/`: GPS/IMU/leg-odom fusion, ground truth, trajectory metrics, batch experiments
- `go2_perception/`: depth-camera verification, realistic depth noise, detections lifted to 3D
- `go2_voice/`: Vietnamese voice-command pipeline with a safety layer and its test harness
- `go2_navigation/`: Nav2 parameters for this robot + GPS waypoint following
- `go2_bringup/`: one launch and one topic contract for simulation and the real Go2
- `tools/`: sanity-check script and world generators

## Localization, SLAM, navigation, voice

See **[docs/STACK.md](docs/STACK.md)** for how to run each stack,
**[docs/EXPERIMENTS.md](docs/EXPERIMENTS.md)** for the GPS-fusion experiment
protocol and results, and **[docs/FINDINGS.md](docs/FINDINGS.md)** for the bugs
found while building them (including a GPS noise model that was wrong by five
orders of magnitude).

```bash
# everything at once: simulation + GPS fusion, with RViz
ros2 launch go2_localization go2_gps_sim.launch.py rviz:=true

# health check of the whole interface
ros2 run go2_bringup interface_check -- --seconds 10
```

## Contributing

Contributions are welcome! Please feel free to submit a Pull Request.

1. Fork the repository
2. Create your feature branch (`git checkout -b feature/AmazingFeature`)
3. Commit your changes (`git commit -m 'feat: Add some AmazingFeature'`)
4. Push to the branch (`git push origin feature/AmazingFeature`)
5. Open a Pull Request

## Acknowledgements

This project builds upon and incorporates work from the following projects:

* [Unitree Robotics](https://github.com/unitreerobotics/unitree_ros) - For the Go2 robot description (URDF model)
* [CHAMP](https://github.com/chvmp/champ) - For the quadruped controller framework
* [CHAMP Robots](https://github.com/chvmp/robots) - For robot configurations and setup examples
* [unitree-go2-ros2](https://github.com/anujjain-dev/unitree-go2-ros2) - ROS 2 package with gazebo classic

## License
