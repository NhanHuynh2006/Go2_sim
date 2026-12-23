# Go2 sim stack — what was added and how to run it

Five packages sit next to the upstream ones. Upstream code is touched as little
as possible (only `unitree_go2_sim/launch/unitree_go2_launch.py` and two sensor
files, all documented in [FINDINGS.md](FINDINGS.md)), so future merges from
`khaledgabr77/unitree_go2_ros2` stay easy.

| Package | Phase | What it does |
|---|---|---|
| `go2_localization` | 1, 2 | GPS covariance relay, navsat_transform + global EKF, ground truth, trajectory logging/metrics, batch experiments, cloud→scan |
| `go2_perception` | 3 | Depth camera verification, realistic depth noise, detections lifted to 3D |
| `go2_voice` | 4 | Vietnamese intent parser, safety layer, fuzz + latency harness |
| `go2_navigation` | 5 | Nav2 parameters tuned for this robot, GPS waypoint following |
| `go2_bringup` | 6 | One launch and one topic contract for sim and real robot |

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash

# unit tests (the workspace must be sourced first — they import the packages)
python3 -m pytest src/unitree_go2_ros2/go2_voice/test \
                  src/unitree_go2_ros2/go2_localization/test -q
```

---

## Phase 0 — sanity check

```bash
ros2 launch unitree_go2_sim unitree_go2_launch.py rviz:=true    # terminal 1
./tools/phase0_sanity_check.sh                                  # terminal 2
```

Writes `/tmp/go2_phase0_report.txt`, exits non-zero if any expected topic is
silent, and records rates, GPS fix, camera intrinsics, cloud fields, TF and the
CPU/RAM/GPU budget. Measured here (headless, RTX 4060):

```
/clock 958 Hz   /imu/data 97 Hz   /gps/fix 9.7 Hz   /odom 49 Hz
/joint_states 246 Hz   /velodyne_points/points 9.9 Hz   /unitree_lidar/points 9.9 Hz
/d455/depth_image 13.9 Hz   /d455/points 14.1 Hz   /rgb_image 9.8 Hz
PASS — every expected topic is publishing
```

New launch arguments on the simulation itself:

| Argument | Default | Meaning |
|---|---|---|
| `headless` | `false` | Gazebo server only — batch runs, no GUI |
| `use_gps` | `false` | Drop the static `map->odom` so a global EKF can own it |
| `ground_truth` | `true` | Bridge the pose publisher to `/ground_truth/pose_v` |
| `world` | `default.sdf` | Now actually honoured (it was ignored before) |

---

## Phase 1 — GPS / IMU / leg-odometry fusion

```
/gps/fix ──[gps_covariance_relay]──▶ /gps/fix_cov ──┐
                                                     ├─▶ navsat_transform ─▶ /odometry/gps ─┐
/imu/data ───────────────────────────────────────────┘                                      │
                                                                                            ▼
/odom (leg odom + IMU, odom frame) ────────────────────────────────────▶ ekf_filter_node_map ─▶ /odometry/global
                                                                              └─▶ TF map→odom
```

Run the whole thing with one command:

```bash
# interactive, with RViz
ros2 launch go2_localization go2_gps_sim.launch.py rviz:=true

# a single logged experiment, headless, robot drives a rectangle
ros2 launch go2_localization go2_gps_sim.launch.py \
    headless:=true drive:=true log:=true \
    gps_sigma:=3.0 seed:=2 run_name:=D_sigma3.0_seed2
```

or attach the localization to an already-running simulation:

```bash
ros2 launch unitree_go2_sim unitree_go2_launch.py use_gps:=true
ros2 launch go2_localization gps_localization.launch.py
```

Key arguments: `gps_sigma` (target horizontal noise in metres — extra noise is
injected on top of the 0.5 m the sensor already has), `gps_dropout`,
`dropout_start/duration/period`, `use_leg_odom`, `use_gps`, `seed`, `log`,
`run_name`, `log_duration`.

**Nodes**

* `gps_covariance_relay` — stamps a real covariance (the sensor publishes zeros),
  injects extra noise for the σ sweep, and can withhold fixes to simulate an
  outage.
* `ground_truth_odom` — `/gazebo/odom` (exact model pose) → `/ground_truth/odom`
  in the `map` frame, so ATE needs no trajectory alignment.
* `traj_logger` — one CSV plus TUM files per source, sampled on the ground-truth
  clock. `evo` reads the TUM files directly.
* `waypoint_driver` — a fixed open-loop `/cmd_vel` schedule, so every
  configuration receives the same commanded motion.

* `odom_degrader` — gives the simulator's leg odometry the errors a real
  quadruped has. Without it the odometry is accurate to 0.6 % of path, GPS fusion
  has nothing to correct, and the experiment measures nothing that transfers to
  hardware (FINDINGS F19).

```bash
ros2 launch go2_localization go2_gps_sim.launch.py degrade_odom:=true \
    odom_scale_error:=0.94 odom_yaw_bias:=0.3 odom_yaw_walk:=0.2
```

**Experiments** — see [EXPERIMENTS.md](EXPERIMENTS.md). Configurations A-G use
the simulator's own odometry; H, I and J degrade it first.

---

## Phase 2 — LiDAR SLAM

Pre-checks that decide which SLAM is worth building (both verified here):

```bash
ros2 topic echo /velodyne_points/points --field fields --once
# x,y,z,intensity (float32), ring (uint16) — no per-point 'time' field
```

No `time` field means FAST-LIO2 cannot de-skew properly. Start with the two that
do not need it.

**2D (slam_toolbox)** — the scan converter ships here, so only slam_toolbox needs
an apt install:

```bash
sudo apt install -y ros-humble-slam-toolbox        # optional but recommended
ros2 launch go2_localization slam_2d.launch.py     # runs with or without it
```

The launch prefers `pointcloud_to_laserscan` if installed and falls back to the
package's own `pointcloud_to_scan` node (measured: 9.9 Hz `/scan`, 720 bins).
Do not run this next to the global EKF — both publish `map->odom`.

**3D (KISS-ICP)** — built and measured here; see EXPERIMENTS.md for the numbers
(it does not beat the EKF or leg odometry on this robot yet).

```bash
cd ~/ros2_ws/src && git clone https://github.com/PRBonn/kiss-icp
# Sophus needs CMake >= 3.24; Ubuntu 22.04 ships 3.22. Without sudo:
#   curl -L https://github.com/Kitware/CMake/releases/download/v3.28.6/cmake-3.28.6-linux-x86_64.tar.gz \
#     | tar -xz -C ~/.local/opt && export PATH=~/.local/opt/cmake-3.28.6-linux-x86_64/bin:$PATH
cd ~/ros2_ws && colcon build --packages-select kiss_icp && source install/setup.bash

# runs KISS-ICP off the TF tree and logs it next to ekf/legodom/gps
ros2 launch go2_localization lidar_odom.launch.py log:=true run_name:=lidar_cmp
```

**Repairing the cloud first** — `cloud_timestamper` is what makes any of the 3D
pipelines work here. It adds the per-point `time` field (azimuth is an exact
clock for an ideal spinning sensor) and drops the ~48 % of points that Gazebo
leaves at inf/NaN, which KISS-ICP would otherwise copy straight into its voxel
map:

```bash
ros2 run go2_localization cloud_timestamper --ros-args -p use_sim_time:=true
# /velodyne_points/points -> /velodyne_points/points_t
```

Run scan matching in a world with vertical structure (`worlds/urban.sdf`); on
flat ground 80 % of the returns are the ground plane, x, y and yaw are
unobservable, and the solver teleports (FINDINGS F14).

**FAST-LIO2** — the most accurate estimator on this robot (0.022 m ATE). Config
is `go2_localization/config/fast_lio_go2.yaml`: VLP-16 scan lines,
`timestamp_unit: 0` for our seconds-based `time` field, and the LiDAR-to-IMU
extrinsic read off the URDF. Its dependency chain is the awkward part, and none
of it needs root:

```bash
# 1. Livox SDK2 (livox_ros_driver2 links against it, Livox hardware or not)
cd /tmp && git clone https://github.com/Livox-SDK/Livox-SDK2
cd Livox-SDK2 && mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=~/.local && make -j8 && make install

# 2. the driver, for its CustomMsg type only
cd ~/ros2_ws/src && git clone https://github.com/Livox-SDK/livox_ros_driver2
cp livox_ros_driver2/package_ROS2.xml livox_ros_driver2/package.xml
cd ~/ros2_ws && colcon build --packages-select livox_ros_driver2 --cmake-args \
    -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
    -DLIVOX_LIDAR_SDK_LIBRARY=~/.local/lib/liblivox_lidar_sdk_shared.so \
    -DLIVOX_LIDAR_SDK_INCLUDE_DIR=~/.local/include

# 3. pcl_ros (ros-humble-pcl-ros is not installed here; PCL itself is)
cd ~/ros2_ws/src && git clone -b humble https://github.com/ros-perception/perception_pcl
cd ~/ros2_ws && colcon build --packages-select pcl_ros

# 4. FAST-LIO2 itself - with submodules, or ikd-Tree is missing and CMake says
#    "No SOURCES given to target: fastlio_mapping"
cd ~/ros2_ws/src && git clone --recurse-submodules https://github.com/Ericsii/FAST_LIO
cp unitree_go2_ros2/go2_localization/config/fast_lio_go2.yaml FAST_LIO/config/go2.yaml
cd ~/ros2_ws && colcon build --packages-select fast_lio --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The old note that FAST-LIO2 needs `livox_ros_driver2`
(even without a Livox). `MIT-SPARK/spark-fast-lio` has the closest Velodyne
config. Only worth it after KISS-ICP gives a baseline.

Compare any of them against ground truth with the same tooling:

```bash
# both pipelines, the cloud repair they need, and a logger, in one command
ros2 launch go2_localization lidar_odom.launch.py log:=true run_name:=four_way

# 2D SLAM, scored through TF instead of a topic
ros2 launch go2_localization slam_2d.launch.py
ros2 run go2_localization slam_eval --ros-args -p use_sim_time:=true \
    -p duration:=140.0 -p save_path:=/tmp/slam_eval.csv
```

`slam_eval` removes the fixed offset between slam_toolbox's map origin (the
robot's pose when SLAM started) and the world origin before scoring — without
that it reports the offset rather than the error.

---

## Phase 3 — depth camera and perception

```bash
ros2 run go2_perception depth_verify                       # PASS/FAIL report
ros2 launch go2_perception perception.launch.py            # depth noise + 3D lifting
ros2 launch go2_perception perception.launch.py yolo:=true # + YOLO (pip install ultralytics)
```

`depth_noise` adds what Gazebo does not: axial noise σ = k·z² (k ≈ 1e-3),
dropout pixels and a hard range limit. Tuning perception on Gazebo's perfect
depth is the fastest way to build something that fails on hardware.

`detection_range` turns `vision_msgs/Detection2DArray` + depth into
`Detection3DArray`, using the median depth of the central part of each box, and
publishes in the optical frame (see F7 in [FINDINGS.md](FINDINGS.md)).

**Scoring the perception pipeline.** `worlds/detection.sdf` puts three stop signs
and two footballs at coordinates recorded in
`go2_perception/config/objects_ground_truth.json`, so the estimate can be scored
rather than eyeballed. Gazebo Fuel was unreachable from this machine and a grey
box is not a COCO class, so the textures are generated
(`unitree_go2_description/materials/textures/`) — YOLOv8n reads the stop sign at
0.95 confidence and the football at 0.52.

```bash
ros2 launch go2_localization go2_gps_sim.launch.py headless:=true \
    world:=$(ros2 pkg prefix unitree_go2_description)/share/unitree_go2_description/worlds/detection.sdf
ros2 launch go2_perception detection_eval.launch.py
```

`detection_eval` splits every error into **range** (what the depth measurement
controls) and **lateral** (what the box and the intrinsics control) — a single 3D
distance hides which half of the pipeline is wrong — and counts objects that were
never detected and detections that match nothing.

---

## Phase 4 — GoVoice bridge

```bash
ros2 launch go2_voice govoice.launch.py
ros2 topic pub --once /voice/text std_msgs/String "{data: 'đi thẳng 2 mét'}"
```

```
/voice/text ─▶ intent_parser ─▶ /voice/intent (JSON)
                             └▶ /voice/cmd ─▶ safety_layer ─▶ /cmd_vel
                                                  ▲
                              /velodyne_points/points (obstacle veto)
```

The safety layer is the only publisher of `/cmd_vel` in this pipeline. Four
guards, each of which can only reduce motion: velocity caps below the gait limits
(0.2 / 0.15 / 0.35 vs the gait's 0.3 / 0.25 / 0.5), a 0.7 s watchdog, an obstacle
veto (stop at 0.6 m, linear slow-down from 1.2 m, and a veto when there is no
obstacle data at all), and acceleration limiting.

Test harness:

```bash
ros2 run go2_voice fuzz_test -- --iterations 5000        # parser only
ros2 run go2_voice fuzz_test -- --ros --iterations 12    # through the live sim
ros2 run go2_voice latency_probe -- --trials 15
```

Measured here: 5 000 fuzzed utterances with no invariant violation (after fixing
two real defects, F8), obstacle veto confirmed (54 consecutive ticks of
`vx = 0.0` with an obstacle 4.2 m ahead inside a 5 m stop band), and end-to-end
latency text→`/cmd_vel` of median 30 ms, p95 88 ms, max 95 ms.

Known limits, unchanged from the plan: CHAMP is a generic gait controller, so
dynamics differ from the real Go2, and the Unitree high-level commands
(`StandUp`, `Damp`, `BalanceStand`, `Hello`) do not exist here. Simulation tests
the software logic, not the controller tuning.

---

## Phase 5 — Nav2

```bash
# localisation first (Nav2 needs map -> odom from somewhere)
ros2 launch go2_localization go2_gps_sim.launch.py headless:=true \
    world:=$(ros2 pkg prefix unitree_go2_description)/share/unitree_go2_description/worlds/urban.sdf

ros2 launch go2_navigation navigation.launch.py
ros2 run go2_navigation gps_waypoint_follower -- --waypoints waypoints.yaml
```

```
planner_server ─▶ /plan ─▶ SmoothPath ─▶ controller_server ─▶ /cmd_vel_nav
                                          behavior_server  ─┘        │
                                                     cmd_vel_calibrator
                                                                     ▼
                                                                 /cmd_vel ─▶ CHAMP
```

Everything specific to this robot is in that diagram or in the numbers below:

* **The servers are declared in our launch, not included from `nav2_bringup`.**
  Its bringup gives no way to remap `cmd_vel`, and its lifecycle manager races
  the servers it just spawned (FINDINGS F15, F20).
* **`cmd_vel_calibrator`** scales Nav2's commands by the gait's measured
  tracking — 41 % of a linear command, 59 % of an angular one — clamped to the
  gait's own limits, so calibration can never become a way to exceed them.
  `ros2 run go2_navigation cmd_vel_calibrator --calibrate` re-measures both.
* **`behavior_trees/navigate_go2.xml`** clears costmaps and backs out before it
  ever spins, because this gait drifts backwards while turning on the spot, and
  it smooths the planner's grid path before following it.
* **Costmaps**: 40 m rolling global (obstacle + inflation), 8 m local (adds the
  depth voxel layer), `footprint_clearing_enabled` on both — the LiDAR cannot see
  inside 0.75 m, so a stray mark under the robot can never be ray-traced away and
  the planner rejects every goal with "starting point in lethal space".

Measured: 4/4 goals reached, 0.30-0.58 m final error, ~20 s per 2.5 m leg.

## Phase 6 — sim and real behind one interface

```bash
ros2 launch go2_bringup bringup.launch.py sim:=true localization:=true voice:=true
ros2 launch go2_bringup bringup.launch.py sim:=false backend:=go2_ros2_sdk
ros2 run go2_bringup interface_check -- --seconds 10
```

`config/interfaces.yaml` is the contract: canonical topic names and types, the
canonical frames, and per-backend mappings (`sim`, `go2_ros2_sdk`,
`unitree_sdk2`) with explicit notes about what each backend cannot do (a stock
Go2 has no GPS and no depth camera; `unitree_sdk2` takes sport-mode requests, not
`Twist`). `topic_adapter` bridges names generically; `interface_check` reports
which parts of the contract a running system satisfies — run it on both and diff.

Verified on the simulation: all 10 canonical topics present with correct types
and non-zero rates, all 6 canonical frames resolvable.

---

## Phase 7 — 3D Gaussian Splatting and a scene graph

Neither trains a model here; both produce the input a model needs, which is the
part a simulator is uniquely good at.

**`gsplat_recorder`** writes a nerfstudio/gsplat `transforms.json` dataset of
posed RGB frames — ground-truth poses, not a COLMAP guess.

```bash
ros2 run go2_perception gsplat_recorder --ros-args -p use_sim_time:=true \
    -p output_dir:=~/go2_gsplat/run1 -p min_translation:=0.15
# ~/go2_gsplat/run1/{images/, transforms.json}  ->  ns-train splatfacto --data ...
```

Frames are kept only when the camera has moved (15 cm or 10° by default), and the
pose is converted from the ROS optical convention to the OpenGL convention
`transforms.json` expects — getting that wrong is the usual reason a splat trains
to mush. Verified: 173 frames, `fx = fy = 347.3`, 85.3° horizontal field of view,
every rotation matrix with determinant +1.

**`scene_graph`** turns the per-frame `Detection3DArray` into something
persistent: objects with an id, a class, a position in `map` averaged over
sightings, and relations (`near`, `above`, `left_of` / `right_of` from the
robot's viewpoint).

```bash
ros2 run go2_perception scene_graph --ros-args -p use_sim_time:=true \
    -p save_path:=/tmp/go2_scene_graph.json
ros2 topic echo /scene_graph/json --once      # /scene_graph/markers for RViz
```

An object is exported only after three sightings above 0.5 confidence. Measured
in `detection.sdf`: the two most-seen objects landed at (3.99, −0.14, 0.69) and
(5.99, 2.37, 0.67) against true (4.0, 0.0, 0.9) and (6.0, 2.5, 0.9).

---

## Phase 8 — several robots in one world

```bash
ros2 launch unitree_go2_sim multi_robot_launch.py robots:=3 headless:=true
ros2 topic pub /go2_1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

Each robot gets its own namespace, controller manager, CHAMP stack and TF subtree
(`go2_0/base_link`, `go2_1/base_link`, …). What had to change, and why, is in
FINDINGS F21:

| Blocker | Fix |
|---|---|
| Gazebo topics hard-coded in the xacro | `robot_ns` argument prefixes every `<topic>` and `<gz_frame_id>`; empty leaves single-robot names unchanged |
| One `controller_manager` for the world | `gz_ros2_control` takes `<ros><namespace>` from the same argument |
| Parameter files keyed on bare node names | `ros_control.yaml` keyed `/**` and `/**/joint_group_effort_controller` |
| TF frames collided | `robot_state_publisher` runs with `frame_prefix` |
| `TimerAction` silently dropped the namespace | each timer pushes it again inside itself |

Verified with two robots: commanded 0.4 m/s and 0.6 rad/s respectively, `go2_0`
walked 3.5 m while `go2_1` turned in place.

---

## Phase 8 (continued) — terrain and domain randomization

```bash
./tools/make_worlds.py terrain -o unitree_go2_description/worlds/terrain.sdf
ros2 launch unitree_go2_sim unitree_go2_launch.py \
    world:=$(ros2 pkg prefix unitree_go2_description)/share/unitree_go2_description/worlds/terrain.sdf

./tools/make_worlds.py random --seed 7 -o /tmp/random_7.sdf
ros2 launch unitree_go2_sim unitree_go2_launch.py world:=/tmp/random_7.sdf
```

`terrain.sdf` has a staircase (8 × 10 cm steps), a ramp, pillars and blocks.
Random worlds vary lighting direction and brightness, ground friction
(µ ∈ [0.35, 1.2]), ground colour and obstacle layout, with the spawn area kept
clear and the geographic datum fixed so GPS results stay comparable.

Multi-robot spawning **is** implemented — see the Phase 8 section above for
`multi_robot_launch.py` and what had to change in the xacro, the controller
parameter file and the launch to make it possible.
