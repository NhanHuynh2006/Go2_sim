# Findings — what was actually broken (and what the plan got wrong)

Every item below was measured on this machine (Ubuntu 22.04, ROS 2 Humble,
Gazebo Harmonic 8.15, RTX 4060), not inferred from reading code.

The three that matter most, if you read nothing else:

* **F17** — one TF edge carried the robot's heading, and it silently broke leg
  odometry, 2D SLAM, Nav2 and LiDAR odometry at once. F10 and F12 are symptoms
  of it that were found and patched first.
* **F11** — leg odometry never ran at all in Gazebo, because the estimator waits
  for a topic the controller only publishes outside Gazebo. Two experiment
  matrices were collected against a stationary estimate before this surfaced.
* **F19** — once fixed, the simulated leg odometry is *too good* (0.6 % of path)
  for GPS fusion to be measurable against it. Simulation flatters dead reckoning;
  that has to be corrected for deliberately, or the experiment measures nothing.

---

## F1. The simulated GPS was ~111 000× noisier than advertised 🔴 critical

`unitree_go2_gazebo.xacro` declared:

```xml
<horizontal><noise type="gaussian"><stddev>0.5</stddev></noise></horizontal>
```

and both the README and the plan read that as "0.5 m horizontal accuracy,
u-blox class". It is not. `gz-sensors` applies NavSat horizontal position noise
to **latitude/longitude in degrees**, so 0.5 meant 0.5° ≈ **55 km**.

Measured before the fix (robot standing at the datum 10.8506 N, 106.7718 E):

```
lat n=137 mean=10.86114 std=0.512425 deg = 57043 m
lon n=138 mean=106.75783 std=0.519153 deg = 56743 m
```

navsat_transform duly locked its datum onto a fix ~50 km away, and the global EKF
reported the robot at `x = -19277 m, y = 9565 m`.

**Fix** (`unitree_go2_description/urdf/unitree_go2_gazebo.xacro`): express the
horizontal sigma in degrees, `0.5 m / 111320 m·deg⁻¹ = 4.4915e-6`. Vertical noise
*is* applied in metres (altitude), so `0.8` there was already correct.

Measured after the fix:

```
lat n=110 mean=10.8505987 (datum 10.8506) std = 0.48 m
```

Longitude degrees are shorter by cos(lat); at 10.85° N the same angular sigma is
0.49 m, i.e. within 2 % of the horizontal spec — close enough to treat the sensor
as isotropic in the horizontal plane.

> Anyone quoting "0.5 m GPS" from this repo before this fix was quoting a number
> that never existed. Any GPS-fusion result produced on the old model is void.

---

## F2. `/odom` had two publishers 🔴 critical

`gz-sim-odometry-publisher-system` (declared in `unitree_go2_gazebo.xacro`)
published the *exact* model pose, and `unitree_go2_launch.py` bridged it to
`/odom` — the same topic the CHAMP `footprint_to_odom_ekf` publishes its estimate
on. Two publishers, interleaved messages, and every subscriber (including the
global EKF and any evaluation script) received a random mixture of ground truth
and estimate.

```
$ ros2 topic info /odom
Type: nav_msgs/msg/Odometry
Publisher count: 2
```

**Fix**: the bridge now remaps it to `/gazebo/odom`. That topic is ground truth
and is used as such by `go2_localization/ground_truth_odom`; `/odom` is the
estimate again, with one publisher.

---

## F3. The launch file did not start at all on this environment 🔴 critical

```
[ERROR] [launch]: Unable to parse the value of parameter robot_description as yaml.
```

`launch_ros` tries to YAML-parse the output of a `Command` substitution; a URDF
starting with `<?xml …` is not YAML. The three parameters carrying the robot
description (`robot_description`, and `urdf` on both CHAMP nodes) now go through
`ParameterValue(..., value_type=str)`.

---

## F4. A leaked `robot_state_publisher` silently poisons the next run 🟠 process

While debugging F1 the simulation kept spawning a robot with the *old* sensor
parameters, minutes after the file was fixed. Cause: an earlier launch had been
killed by name (`gz sim`, bridges, EKFs) but its `robot_state_publisher`
survived, kept publishing a transient-local `/robot_description`, and
`ros_gz_sim create -topic robot_description` picked up the stale one.

**Fix**: `run_experiments.py` kills the whole process group and then sweeps by
name — including `robot_state_publisher`, `static_transform_publisher` and
`rviz2`, which routinely outlive a SIGINT to the launch group.

Practical rule: **between runs, verify nothing survived**

```bash
pgrep -fa "gz sim|robot_state_publisher|parameter_bridge|ekf_node"
```

---

## F5. `read_points_numpy()` cannot read the Velodyne cloud 🟡

```
AssertionError: All fields need to have the same datatype. Use `read_points()` otherwise.
```

The cloud carries `x, y, z, intensity` as float32 and `ring` as uint16, and
`sensor_msgs_py.point_cloud2.read_points_numpy()` checks *all* fields of the
message, not just the requested ones. Both cloud consumers
(`pointcloud_to_scan`, `safety_layer`) use the structured `read_points()`
instead.

---

## F6. The point cloud has no per-point `time` field 🟡 blocks FAST-LIO

```
$ ros2 topic echo /velodyne_points/points --field fields --once
[x(float32), y(float32), z(float32), intensity(float32), ring(uint16)]
```

FAST-LIO2 needs a per-point timestamp for motion de-skewing and will warn
`Failed to find match for field 'time'`. Options, in increasing order of effort:
use KISS-ICP (no per-point time needed), synthesise the field from the ring index
and the scan period, or accept the de-skewing loss at walking speed (~0.25 m/s,
i.e. ~2.5 cm of motion per 100 ms scan — small but not zero).

---

## F7. The depth camera exists, and the README says it does not 🟢

`realsense_d455.xacro` has been included from the robot xacro all along.
Verified live (`ros2 run go2_perception depth_verify`):

```
[PASS] /d455/camera_info: 108 messages     [PASS] /d455/depth_image: 106 messages
[PASS] intrinsics fx=347.3 fy=347.3 cx=320.0 cy=240.0 (640x480)  → HFOV 85.3°
[PASS] depth encoding 32FC1, 49.2 % valid pixels, range 0.46 .. 18.79 m
[PASS] TF base_link -> d455_camera_depth_optical_frame (0.291, 0.048, 0.076)
RESULT: PASS
```

Two real issues around it:

* **far clip was 10 m** — too short for outdoor navigation. Raised to 20 m; the
  measured maximum went from ~10 m to 18.79 m, confirming the change is live.
* **frame convention**: Gazebo stamps `camera_info` and the depth image with the
  *body* frame `d455_camera_link` (X forward), while anything computed from
  pixels follows REP-103 optical convention (Z forward). `detection_range`
  therefore publishes into `d455_camera_depth_optical_frame`; publishing under
  the body frame would rotate every detection by 90°.

---

## F8. Two parser defects, found by the fuzzer, not by review 🟠 safety

The offline fuzz harness (5 000 utterances) found:

* `"đi thẳng 999999 mét"` produced a valid forward intent — the robot would walk
  until something stopped it. Magnitudes are now clamped (`MAX_DISTANCE_M = 50`,
  `MAX_ANGLE_DEG = 360`) and anything above becomes UNKNOWN, i.e. no motion.
* `"đi thẳng -5 mét"` also produced forward motion, because normalisation
  stripped the minus sign before the number was read. `-` now survives
  normalisation and a negative magnitude is rejected.

Both are exactly the class of failure that is cheap to find in simulation and
expensive to find on hardware.

---

## F10. Neither EKF was fusing the IMU heading at all 🔴 critical

Symptom, from the first experiment batch: the yaw RMSE of every estimate was
~95-100 deg in every configuration. Not drift — the estimated heading simply
never moved.

Measured with all sources sampled at the same instants while the robot turned in
place at 0.4 rad/s:

```
  t       ground_truth       imu      champ /odom   EKF(base_footprint)   EKF(base_link)
  4.0             29.2      29.3             1.1                   1.1             29.3
 10.0            108.7     109.1             0.7                   0.9            108.7
 16.0           -166.6    -166.6            -0.3                  -0.4           -166.5
```

The IMU is fine (it matches ground truth to 0.5 deg). The filters are not.

`robot_localization`'s debug log gives the mechanism:

```
------ RosFilter<T>::preparePose (imu0_pose) ------
Final target frame for imu0_pose is base_footprint
Could not transform measurement into base_footprint. Ignoring...
Did *not* enqueue measurement for imu0_pose
```

Every IMU sample is dropped, because the filter must express the measurement in
its `base_link_frame`, and CHAMP's state estimator publishes the **full body
orientation, yaw included**, on `base_footprint -> base_link`. Under REP-105
`base_footprint` is the ground projection of `base_link` and shares its yaw;
here it does not, so transforming the IMU orientation into `base_footprint`
subtracts exactly the heading that was being measured. The result is a filter
whose heading is pinned at zero forever.

**Fix**: the global EKF uses `base_link_frame: base_link` (a fully static chain
from `imu_link`), plus `transform_timeout: 0.05` so a sample stamped slightly
ahead of the newest TF is not dropped. After the change, on the same rectangle:

```
EKF yaw error: mean 0.4 deg, max 2.9 deg   (was ~95 deg)
```

That fixed the global EKF, but it treated the symptom: `footprint_to_odom_ekf`
was still dropping the IMU, and its `/odom` orientation was still meaningless.
**F17 is the actual cause** and fixes it at the source; read the two together.

> The first full experiment matrix (21 runs) was collected before this was found
> and had to be discarded. Fusing "IMU yaw" that the filter silently drops is
> precisely the kind of result that survives peer review and then fails on
> hardware — and the matrix had to be discarded twice more before F11, F17 and
> F19 were all understood.

---

## F11. CHAMP's leg odometry never worked in Gazebo — zero velocity, always 🔴 critical

`/odom` reported the robot standing at the origin while it walked away:

```
/odom/raw      pos=( 0.00,  0.00)  vx=+0.000     <- leg odometry
/odom          pos=( 0.00,  0.00)  vx=+0.000     <- CHAMP's EKF on top of it
/gazebo/odom   pos=( 1.42, -0.04)  vx=+0.134     <- ground truth
```

`state_estimation.cpp` synchronises **two** topics before it computes anything:

```cpp
joint_states_subscriber_.subscribe(...,  "joint_states");
foot_contacts_subscriber_.subscribe(..., "foot_contacts");
this->sync = std::make_unique<Sync>(SyncPolicy(10), joint_states_, foot_contacts_);
```

and the controller only publishes `/foot_contacts` when it is **not** in Gazebo
(`publish_foot_contacts_ && !in_gazebo_`), because upstream expects a Gazebo
contact-sensor plugin to fill that topic instead. There is no such bridge in this
Gazebo Harmonic setup, so the synchroniser never fired and the odometry callback
never ran. The topic published at its timer rate the whole time — with a state
that was never updated.

**Fix**: publish the gait generator's stance flags in Gazebo too (the same signal
CHAMP uses on hardware without contact sensors) and enable
`publish_foot_contacts` in the sim launch. After the fix `/foot_contacts` runs at
200 Hz and `/odom` follows the robot.

> This invalidates the `legodom` column of the first experiment matrix: it scored
> a stationary estimate, and an SE(2)-aligned stationary estimate simply reports
> the radius of the trajectory (~2 m), which is exactly what the table showed.
> The GPS-vs-EKF comparison survives — `robot_localization` fuses odometry
> *velocity*, and zero velocity acts as a (wrong but harmless) damping prior —
> but the no-GPS baseline and the leg-odometry ablation must be re-run.

---

## F12. A static `base_footprint -> base_link` silently deleted the robot's attitude 🔴 critical

The sim launch ran `base_to_footprint_ekf` (which publishes a *dynamic*
`base_footprint -> base_link` carrying body roll, pitch, yaw and height) **and** a
static identity publisher for the same edge. tf2 gives static transforms
priority, so the dynamic one was discarded and TF said the robot never tilts and
never turns.

Everything that reads the pose through TF was broken by this, silently:

* slam_toolbox's motion prior never rotated, so its estimate drove in a straight
  line at ~+x forever while the robot walked a rectangle;
* Nav2's costmaps and controller had the same defect;
* KISS-ICP with `base_frame: base_link` (45.7 m ATE) versus `base_frame: ""`
  (6.4 m) — the 7x difference that looked like a KISS-ICP quirk was this.

Topic-based consumers (the global EKF experiments) were unaffected, which is why
it survived a whole experiment matrix.

**Fix**: delete the static publisher; the EKF owns that edge.

---

## F13. Leg odometry underestimates distance by 1.25x 🟠

With the odometry alive (F11), it is still short. Measured against ground truth
on straight runs:

```
forward 20 s: odom=2.03 m  truth=2.53 m  ratio 1.25
forward 15 s: odom=0.20 m  truth=0.25 m  ratio 1.24
```

Foot slip, and exactly what CHAMP's `gait.odom_scaler` is for. 0.9 * 1.25 =
**1.125**; after the change the ratio is 0.991. Scale matters more than drift for
anything that uses odometry as a *prior* (slam_toolbox, Nav2): a 25 % scale error
puts the true motion outside the scan matcher's search window.

---

## F14. KISS-ICP does work — the world was the problem 🟢 resolved

Three separate defects had to be cleared before 3D LiDAR odometry ran at all.

1. **Half the cloud was NaN.** Gazebo keeps the scan grid rectangular and writes
   inf/NaN where a beam got no return (48 % of points here). KISS-ICP's
   `PointCloud2ToEigen` (ros/src/Utils.hpp) copies every point with no finiteness
   check — a real Velodyne driver drops them, so nobody hits this on hardware.
2. **No per-point `time`** (F6), so de-skewing was off on a robot that rolls and
   pitches several degrees per 100 ms sweep.
3. **The scene was flat.** In the terrain world 81.6 % of returns came from the
   ground plane at ~2 m and 2.4 % from anything above body height. A plane
   constrains z, roll and pitch and leaves x, y and yaw free, so the solver slid
   along the ground: per-scan jumps up to 1.9 m (38 m/s) and 375 m of path where
   the robot walked 13 m. Standing still it was stable to 0.16 m over 33 s —
   the failure was geometric, not numerical.

`go2_localization/cloud_timestamper` fixes 1 and 2 (azimuth is an exact clock for
an ideal spinning sensor), and `worlds/urban.sdf` fixes 3 with walls, blocks and
pillars around the test rectangle:

| Configuration | ATE RMSE |
|---|---|
| terrain world, raw cloud, `base_frame: base_link` | 24.7 m |
| terrain world, denser cloud (1800 columns) | 45.7 m |
| terrain world, `base_frame: ""`, tuned | 6.4 m |
| **urban world, timestamped + finite-filtered cloud** | **0.24 m** (0.74 % drift) |

Two runs of the last configuration gave 0.239 m and 0.256 m.

---

## F15. Nav2 fails its own bringup race, and its default BT needs plugins nobody lists 🟠

Two independent startup defects on a stock Humble install:

* `bt_navigator` refused to activate with `Node not recognized: RemovePassedGoals`
  — the default `navigate_to_pose` tree references a dozen BT nodes that a
  hand-written `plugin_lib_names` list usually omits.
* `lifecycle_manager` called `change_state` on `controller_server` **1.3 ms**
  after launching it, before the node had created the service, and declared
  `Failed to bring up all requested nodes` — while the servers went on
  configuring perfectly happily.

**Fix**: list the full plugin set, and bring the stack up in two stages —
Nav2's servers with `autostart: False`, then our own lifecycle manager 12 s later
(`startup_delay`). After that the stack activates cleanly (9 bonds, no errors),
accepts goals and drives the robot; the controller still overshoots the goal by
~4.5 m, which is tuning, not bringup.

---

## F16. CHAMP's odometry integrator was out by a factor of 10^18 🔴 critical

```cpp
double vel_dt = (current_time - last_vel_time_).nanoseconds()/1e-9;   // state_estimation.cpp:154
```

Dividing nanoseconds by 1e-9 multiplies by a billion. The intended conversion is
`/1e9`, so every integration step used a `dt` 10^18 times too large and
`/odom/raw` reached ~1e16 m within a second of startup:

```
/odom/raw   pos=(18480625799397376.00, -14787383421566976.00)
```

It survived because nothing consumes that pose: `footprint_to_odom_ekf` fuses the
*twist*, which is computed separately and was fine. Anyone who plotted
`/odom/raw` would have seen it immediately; anyone who used the filtered output
never noticed.

---

## F17. One TF edge owned the robot's heading, and everything downstream failed 🔴 critical

This is the root cause behind F10 and F12, and behind three separate "bugs" that
looked unrelated.

CHAMP runs two filters. `base_to_footprint_ekf` estimates body attitude and
publishes `base_footprint -> base_link`; `footprint_to_odom_ekf` dead-reckons and
publishes `odom -> base_footprint`. Under REP-105 `base_footprint` is the ground
projection of the body: it carries roll, pitch and height, and **shares the
robot's yaw**. The attitude filter was configured to fuse IMU *yaw* as well, so
the entire global heading sat on that edge instead.

The consequences, each of which was investigated separately before the cause was
found:

* `footprint_to_odom_ekf` has to express the IMU in its own base frame. Going
  through a yaw-carrying edge subtracts exactly the heading being measured, so
  every IMU sample was dropped and leg odometry was integrated along a heading
  pinned at zero. `/odom` walked in a straight line whatever the robot did —
  measured: truth turned into a rectangle ending at (4.90, 5.59), `/odom` reported
  (10.43, 0.74).
* slam_toolbox inherited that as its motion prior and produced a map-frame pose
  that translated but never turned (ATE 3-5 m).
* Nav2's costmaps and controller had the same defect.
* KISS-ICP with `base_frame: base_link` scored 45.7 m against 6.4 m with the TF
  path disabled.

**Fix**: `footprint_to_odom_ekf` owns `odom -> base_link` directly (the IMU
transform is then a static chain), `base_to_footprint_ekf` publishes no TF at all
and keeps providing body attitude on `/odom/local`, and `base_footprint` becomes
a static child of `base_link` so anything looking it up still works. After that,
on an L-shaped test:

```
            odom estimate        ground truth
after leg 1  (1.58, -0.05)  -7.6 deg   (1.50, -0.04)  -8.0 deg
after turn   (1.08, -0.33)  93.6 deg   (1.05, -0.34)  93.6 deg
after leg 2  (1.09,  1.26)  86.4 deg   (1.05,  1.24)  86.6 deg
```

4 cm and 0.2 deg after a 90 deg turn, from a filter that had been reporting a
straight line.

---

## F18. A parameter dict after a parameter file silently wins 🟠

Setting `publish_tf: False` in a launch file did nothing:

```python
parameters=[{'publish_tf': False}, ekf_yaml]      # the file wins
parameters=[ekf_yaml, {'publish_tf': False}]      # the override wins
```

ROS 2 applies `parameters` in order, so anything after a YAML file overrides it —
and anything before it is overridden. The first form left both filters publishing
`base_footprint -> base_link` and `odom -> base_link`, giving `base_link` two
parents; every `map -> base_link` lookup then failed and navsat_transform sat
there logging `Could not obtain map -> base_link transform`. The same trap bit the
KISS-ICP launch, where per-argument defaults were quietly overriding the tuned
config file.

Rule for this repo: a node either takes a config file **or** inline parameters
for a given key, never both.

---

## F19. Simulated leg odometry is far too good to test GPS fusion against 🟠 methodology

After F16 and F17 were fixed, leg odometry scored **0.054 m ATE over a 90 s
walk** — 0.6 % of path. No real quadruped is anywhere near that: feet slip, the
gait model is approximate, and a Go2 on concrete accumulates several percent of
distance error and degrees per minute of heading error.

With odometry that good, GPS fusion has nothing to correct and the experiment
measures nothing that transfers to hardware — the fused estimate is *worse* than
raw odometry, because GPS noise pulls a nearly perfect dead-reckoning solution
around.

**Fix**: `go2_localization/odom_degrader` injects the three errors that dominate
on hardware — a scale error, a heading bias plus random walk, and velocity noise
— all seeded so a configuration replays exactly. Configurations H, I and J in the
matrix use it. With 6 % scale error and 0.3 deg/s of heading drift, odometry
drifts 10.8 % of path, and the IMU-aided filter pulls that back to 1.2 %.

---

## F20. Nav2 needed six separate fixes before the robot reached a goal 🟠

In order of discovery, because each one hid the next:

1. **`bt_navigator` would not activate**: the default tree references BT nodes
   that a hand-written `plugin_lib_names` list omits (`RemovePassedGoals` and a
   dozen more).
2. **The lifecycle manager raced its own servers**, calling `change_state` 1.3 ms
   after spawning `controller_server` and aborting the bringup while the servers
   configured happily. Ours starts 25 s later.
3. **A 120 x 120 m global costmap at 0.1 m with a voxel layer** (1.44 M cells)
   starved the update thread: costmap service calls timed out and the local
   costmap stopped following the robot. 40 m of rolling window, obstacle layer
   only, is eight times cheaper.
4. **The LiDAR sees the robot**: 143 of 706 scan returns came from inside 0.7 m,
   which the costmap marked as obstacles *underneath* the robot. The planner then
   rejected every goal with `starting point in lethal space`. `range_min` is now
   0.75 m, and both costmaps run `footprint_clearing_enabled` — because nothing
   can ray-trace away a mark inside the sensor's blind radius.
5. **The gait tilts the sensor**: slicing the height band in the sensor frame let
   a pitching robot sweep the ground into the scan. `pointcloud_to_scan` now
   slices in a gravity-aligned frame.
6. **The controller span in place and drifted backwards.** With a 0.3 m lookahead
   on a 0.1 m planner grid, the carrot jumped between zig-zag cells, the bearing
   to it flipped sign every cycle, and RPP stayed in rotate-to-heading commanding
   +-0.5 rad/s alternately — while the gait drifts backwards as it spins, so the
   robot walked *away* from the goal at 0.06 m/s while `vx` was never non-zero.
   Fixed by smoothing the path in the BT, a 0.6-1.0 m lookahead, and raising
   `rotate_to_heading_min_angle` to 0.9 rad.

Result: 4 goals out of 4 reached, 0.30-0.58 m final error, ~20 s per 2.5 m leg.

---

## F21. Three things stopped a second robot from existing 🟠

* **Gazebo topics were global.** `velodyne_points`, `imu/data`, `gps/fix`, `d455`
  and `rgb_image` were hard-coded in the xacro, so a second robot would publish
  its sensor data into the first robot's topics. A `robot_ns` xacro argument now
  prefixes every `<topic>` and `<gz_frame_id>`; empty, the single-robot names are
  unchanged.
* **Parameter files keyed on bare node names match nothing under a namespace.**
  `controller_manager:` never matched `/go2_0/controller_manager`, the manager
  came up with no controllers defined, and every spawner failed with `Error
  loading controller`. The file is keyed `/**` and `/**/joint_group_effort_controller`.
* **`TimerAction` breaks `PushRosNamespace`.** The namespace applies while launch
  visits the group; a timer defers its children until after that visit, so both
  robots' CHAMP nodes were created as `/quadruped_controller_node` and fought over
  the same topics. Each timer now pushes the namespace again inside itself.

Two robots then walk independently: commanded 0.4 m/s and 0.6 rad/s respectively,
`go2_0` moved 3.5 m while `go2_1` turned in place.

---

## F22. Environment traps that cost time and are worth writing down 🟢

* **`pkill -f <name>` kills the shell running it**, because the pattern matches
  its own command line. Every sweep here uses `pkill -f '[n]ame'` instead.
* **numpy 2 breaks every ROS binary**: `ultralytics` pulls numpy 2.x, and
  `cv_bridge`, `rclpy` and the rest of Humble are built against 1.x, so the first
  import fails with `AttributeError: _ARRAY_API not found`. Pin `numpy==1.26.4`.
* **`ultralytics` also upgrades setuptools past 80**, which breaks
  `colcon build --symlink-install` (`error: option --uninstall not recognized`).
  Removing the user-level setuptools restores the system 59.6.0 that colcon wants.
* **A Gazebo PBR material renders black** unless the classic `<ambient>` and
  `<diffuse>` are given alongside the `<albedo_map>`; the map tints them rather
  than replacing them.
* **The camera bridge can stop while the simulation runs on.** `/rgb_image` went
  silent on the ROS side after ~20 minutes while `gz topic -e /rgb_image` still
  showed data. Restarting the bridge (or the launch) is the only fix found;
  anything long-running should check its image rate rather than assume.

---

## F20. The extra LiDAR buys nothing — the Go2's own one is as good 🟢 saves money

The question was whether a depth camera alone is enough, or whether a Velodyne
has to be bought. Measured on the same rectangle in `urban.sdf`, same 100 s
window, scored against ground truth:

| Sensor | Pipeline | ATE RMSE | Coverage around the robot |
|---|---|---|---|
| Velodyne VLP-16 (added) | FAST-LIO2 | 0.027 m | 100 % |
| **Unitree L1 (already on the robot)** | **FAST-LIO2** | **0.027 m** | **100 %** |
| Velodyne VLP-16 | KISS-ICP | 0.580 m | 100 % |
| Unitree L1 | KISS-ICP | 1.574 m | 100 % |
| RealSense depth cloud | KISS-ICP | 3.257 m | **23.9 %** |
| leg odometry | — | 0.14 – 0.54 m | — |

Coverage is the fraction of the 360° around the robot that has at least one
return beyond 0.75 m, measured on one sweep:

```
sensor      valid points   coverage   p95 range
velodyne          27101      100.0%      18.8 m
L1                 6783      100.0%      18.2 m
camera           155398       23.9%      18.8 m
```

Three things worth separating out:

* **FAST-LIO2 does not care that the L1 is four times sparser** (6.8k valid points
  against 27k). KISS-ICP cares a great deal — 1.574 m against 0.580 m — because
  it has no IMU to lean on between scans.
* **The camera is not a LiDAR substitute for odometry.** 155k points sound like
  plenty until you notice they all sit inside an 85° cone: 3.257 m of error, and
  KISS-ICP ran at 2.3 Hz instead of 10 because the cloud is 17× denser to
  register. It also lost lock 18 % of the time.
* **The camera is fine as a SLAM sensor when odometry carries it.** 2D SLAM from
  the depth cloud scored 0.061 m — better than from the LiDAR (0.086 m) — but
  mapped 222 m² against the LiDAR's 608 m². Pose came from the odometry prior;
  the map is what the narrow field of view actually cost.

**The extrinsic is what makes or breaks the L1.** It is bolted into the head at
rpy (2.879, 0, 1.5705) — 165° of roll and 90° of yaw — while the Velodyne sits
level on the trunk. Handing FAST-LIO the Velodyne's identity rotation made it
diverge to **11 853 m** before anything looked wrong in the logs. Config:
`go2_localization/config/fast_lio_l1.yaml`, selected by
`lidar_odom.launch.py sensor:=l1`.

---

## F21. What a real Go2 EDU actually looks like, measured over SSH 🔵 hardware

Everything above was measured in simulation. This was measured on the robot
itself (Go2 EDU, Jetson, 2026-08), and the gaps matter for anything that plans
to run on both.

**The robot is not the machine the workspace was built for.** Ubuntu 20.04,
**ROS 2 Foxy** (plus ROS 1 Noetic), aarch64, 6 cores, 7.2 GB RAM. This repository
targets Humble on 22.04, so nothing here runs natively on the robot; the split
is a bridge process on the Jetson and everything else on a workstation.

**Foxy and Humble do interoperate, over Wi-Fi, across DDS vendors.** The robot
runs CycloneDDS, the laptop only has FastDDS installed, and a Humble machine sees
Foxy topics and their payloads without any bridge process — measured 5 Hz on a
test topic, then 43 Hz on real IMU data. Three things had to be right first:

* `~/cyclonedds_ws/cyclonedds.xml` lists **`eth0` only** — the private link to the
  Go2's MCU. Nothing reaches Wi-Fi until `wlan0` is added.
* The `<Interfaces>` element needs Cyclone ≥ 0.8. Foxy's system package is older
  and rejects it, and the failure surfaces as `rmw handle is invalid` with no
  mention of the config. Sourcing `~/cyclonedds_ws/install` fixes it.
* The Unitree SDK creates DDS **domain 0** with its own config; `rclpy` then
  cannot create domain 0 in the same process — `failed to create domain, error
  Precondition Not Met`. The ROS side needs its own domain.

**The L1 LiDAR is fully accessible, and it is better than the simulated one.**

```
rt/utlidar/cloud            15.6 Hz  3638 points  fields x,y,z,intensity,ring,time
rt/utlidar/cloud_deskewed   14.3 Hz 10501 points  fields x,y,z,intensity
```

The raw topic **has a per-point `time` field** — the thing Gazebo omits and that
`cloud_timestamper` exists to synthesise (F6, F14). On hardware, FAST-LIO2 can
de-skew natively and that node is only needed in simulation.

**`rt/utlidar/cloud_deskewed` is 96 % padding.** Of 10 436 points, **10 000 are
exactly (0, 0, 0)** — a fixed-size buffer, zero-filled. They are finite, so a
NaN filter passes every one of them into the voxel map. Use the raw topic, and
filter the origin: `cloud_timestamper` now takes `min_radius` (default 0.05 m)
and the hardware bridge does the same.

**The RealSense is a D435i on USB 2.1.** Present and streaming (`8086:0b3a`,
firmware 5.15.1.55, librealsense 2.54), but the USB link caps it:

| | on USB 2.1 (measured) | on USB 3 |
|---|---|---|
| Depth 640×480 | 30 Hz | 90 Hz |
| Depth 848×480 | 10 Hz | 90 Hz |
| Colour 1920×1080 | 8 Hz | 30 Hz |

640×480 depth at 30 Hz survives, which is enough for perception work, but the
colour stream is nearly useless at 8 Hz. A USB 3 cable or port is worth checking
before blaming anything else. `pyrealsense2` and the `realsense2_camera` ROS
wrapper are both absent — only the C++ CLI tools are installed.

**A Python bridge on the Jetson cannot forward everything.** The Go2 reports
`lowstate` and `sportmodestate` at ~300 Hz each. Forwarding all of it starved the
LiDAR callback of the GIL and the 15.6 Hz cloud came out at **1.6 Hz**.
Decimating state to 50 Hz brought the cloud to 7.6 Hz. Two further details:

* the per-point filter must be vectorised — a Python loop over 4 000 points at
  15 Hz published *nothing at all*, and the topic looked silent with no error;
* the cloud must be published **RELIABLE**. A sweep is ~60 kB, UDP fragments it,
  and over Wi-Fi best-effort loses one fragment and the whole sample with it.
  Discovery still shows a publisher, which makes it look like a subscriber bug.

Measured end to end on the workstation, with the robot lying down:

```
/go2/lidar/points   7.6 Hz   3782 points, frame utlidar, 72.5 % coverage
/go2/imu/data      43.6 Hz   |a| = 9.34 m/s2
/go2/joint_states  43.6 Hz   12 joints
/go2/odom          40.4 Hz
```

Scripts: `go2_bringup/scripts/go2_hardware_bridge.py`, started by
`start_hardware_bridge.sh` with `config/cyclonedds_go2.xml`.

---

## F9. Things the plan and the roadmap assumed that are not true here

| Assumption in the plan | Reality |
|---|---|
| "GPS ~0.5 m, only the covariance is missing" | The covariance was missing *and* the noise was in degrees (F1) |
| "Dual EKF fuses leg-odom + IMU into `/odom`" | True, but `/odom` was also carrying Gazebo ground truth (F2) |
| `traj_eval.py` reads ground truth from the pose-publisher plugin | The pose publisher emits link poses relative to the model, not the model pose in the world; `/gazebo/odom` is the simpler, exact source |
| `random.gauss(0, extra) * 9.0e-6` for extra GPS noise | Only correct for latitude; longitude needs the `cos(lat)` factor (implemented in `gps_covariance_relay`) |
| `sudo apt install ros-humble-slam-toolbox` | Not installed here and cannot be installed without a password — the 2D SLAM path ships with its own scan converter so it is not blocked |
