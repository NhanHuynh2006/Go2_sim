# Findings — what was actually broken (and what the plan got wrong)

Every item below was measured on this machine (Ubuntu 22.04, ROS 2 Humble,
Gazebo Harmonic 8.15, RTX 4060), not inferred from reading code.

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

The simulation's own `footprint_to_odom_ekf` still has the defect — its `/odom`
orientation is meaningless. Anything downstream that needs heading should take it
from `/odometry/global`, from `/imu/data`, or from the composed TF
`odom -> base_link` (which *is* correct, because the missing yaw is exactly what
the `base_footprint -> base_link` edge carries).

> The first full experiment matrix (21 runs) was collected before this was found
> and had to be discarded; it is kept in `~/go2_experiments_pre_yawfix/` for
> comparison only. Fusing "IMU yaw" that the filter silently drops is precisely
> the kind of result that survives peer review and then fails on hardware.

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

## F9. Things the plan and the roadmap assumed that are not true here

| Assumption in the plan | Reality |
|---|---|
| "GPS ~0.5 m, only the covariance is missing" | The covariance was missing *and* the noise was in degrees (F1) |
| "Dual EKF fuses leg-odom + IMU into `/odom`" | True, but `/odom` was also carrying Gazebo ground truth (F2) |
| `traj_eval.py` reads ground truth from the pose-publisher plugin | The pose publisher emits link poses relative to the model, not the model pose in the world; `/gazebo/odom` is the simpler, exact source |
| `random.gauss(0, extra) * 9.0e-6` for extra GPS noise | Only correct for latitude; longitude needs the `cos(lat)` factor (implemented in `gps_covariance_relay`) |
| `sudo apt install ros-humble-slam-toolbox` | Not installed here and cannot be installed without a password — the 2D SLAM path ships with its own scan converter so it is not blocked |
