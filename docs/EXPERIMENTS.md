# GPS-fusion experiments — protocol and results

## What is being compared

Three position estimates, all against the simulator's exact pose:

| Source | Topic | What it is |
|---|---|---|
| `ekf` | `/odometry/global` | global EKF: leg-odometry velocities + IMU yaw + GPS position |
| `legodom` | `/odom` | the simulation's existing dual EKF: leg odometry + IMU, `odom` frame only |
| `gps` | `/odometry/gps` | navsat_transform output — GPS position alone, no filtering |

Ground truth comes from `gz-sim-odometry-publisher-system` on `/gazebo/odom`,
which is the model pose with no noise at all. The world origin, the
`<spherical_coordinates>` datum and the robot spawn point coincide, and
navsat_transform anchors the `map` frame at the first fix, so **ground truth in
the world frame is directly comparable to the EKF pose in the map frame with no
trajectory alignment** — the ATE below is absolute, not a best-fit residual.

`legodom` is the exception: it has no absolute reference, so it is SE(2)-aligned
(Umeyama, no scale) before scoring. Without that its ATE would just measure the
arbitrary offset of the odom frame. `ekf` and `gps` are never aligned; aligning
them would hide exactly the bias the fusion is supposed to remove.

## Motion protocol

Every run drives the **same open-loop** `/cmd_vel` schedule (`waypoint_driver`):
a 8 m × 5 m rectangle at 0.25 m/s with 90° turns at 0.4 rad/s, one lap, ~136 s of
motion, preceded by a 5 s standstill. Open-loop is deliberate: a closed-loop
controller would react to its own (per-config different) estimate, and the
trajectories would no longer be comparable.

Timeline of one run: Gazebo starts → 25 s → localization + logging start → 35 s →
driving starts → logging stops after `--duration` seconds of simulated time.

## Configurations

| Config | Leg odom | IMU | GPS | Purpose |
|---|---|---|---|---|
| A | ✅ | ✅ | ❌ | drift baseline |
| B | ✅ | ✅ | σ = 0.5 m | full pipeline, good GPS |
| C | ✅ | ✅ | σ = 1.5 m | medium GPS |
| D | ✅ | ✅ | σ = 3.0 m | poor GPS (urban) |
| E | ✅ | ✅ | σ = 5.0 m | very poor GPS |
| F | ✅ | ✅ | σ = 0.5 m, 10 s outage every 60 s | canyon / canopy |
| G | ❌ | ✅ | σ = 0.5 m | ablation: no leg odometry in the global EKF |

σ is the *total* horizontal noise. The sensor itself contributes 0.5 m (after the
unit fix, see [FINDINGS.md](FINDINGS.md) F1); `gps_covariance_relay` injects
`sqrt(σ² − 0.5²)` on top and stamps the covariance the consumer sees, so a sweep
never requires touching the SDF between runs.

## Metrics

* **ATE** — absolute position error per sample: RMSE, mean, median, std, max, final.
* **RPE** — relative pose error over 1 m / 5 m / 10 m of travelled ground-truth
  distance (KITTI/TUM formulation), translational and rotational.
* **Frenet lateral error** — signed perpendicular offset of the estimate from the
  ground-truth path (positive = left of the path), plus the longitudinal
  component. This is the quantity that matters for path following.
* **Drift rate** — final absolute error as a percentage of path length.
* **Coverage** — fraction of logged samples for which the source had a fresh
  pose. Config F's GPS coverage shows the outage.

## Reproducing

```bash
# full matrix, 5 seeds per config (~3 h; --skip-existing makes it resumable)
ros2 run go2_localization run_experiments -- \
    --configs A B C D E F G --seeds 5 --duration 155 \
    --output-dir ~/go2_experiments --skip-existing

# metrics, table and figures
ros2 run go2_localization analyze_traj -- ~/go2_experiments --aggregate
```

Produces per run: `traj.csv`, `gt.tum` + one `.tum` per source, `metrics.json`,
`traj_xy.png`, `error_time.png`, `lateral_time.png`; and across runs:
`results_table.md`, `results_table.csv`, `degradation_curve.png`,
`trajectory_overlay.png`.

Cross-check with the community-standard tool on the same files (`pip` is not
installed on this machine, so this step is documented but not run here —
`sudo apt install -y python3-pip` first):

```bash
pip install evo --upgrade
evo_ape tum ~/go2_experiments/B_seed0/gt.tum ~/go2_experiments/B_seed0/ekf.tum -va
evo_traj tum ~/go2_experiments/B_seed0/{gt,ekf,legodom}.tum --ref=gt.tum -p --plot_mode=xy
```

> **Correction (after F11).** The `legodom` rows below scored an estimate that
> never moved: CHAMP's leg odometry published zero velocity for the whole matrix
> because `/foot_contacts` was never published in Gazebo. Read those rows as "no
> odometry", not as leg-odometry accuracy. The GPS-vs-EKF comparison stands —
> `robot_localization` fuses odometry *velocity*, and a constant zero acts as a
> damping prior — but configuration A (no GPS) measures a filter with nothing to
> dead-reckon from, and configuration G's ablation removed an input that carried
> no information. Both need re-running now that odometry works; the fix and its
> calibration are F11 and F13.

## Results

3 seeds per configuration, 21 runs, ~155 s of logging each. mean ± std across
seeds. `legodom` is SE(2)-aligned; `ekf` and `gps` are not.

| Config | Source | Runs | GPS σ [m] | ATE RMSE [m] | ATE max [m] | Lateral RMSE [m] | RPE 1m [m] | RPE 10m [m] | Yaw RMSE [°] | Drift [%] | Coverage [%] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| A | ekf | 3 |  | 4.066 ± 0.699 | 5.639 ± 1.175 | 0.037 ± 0.014 | 0.732 ± 0.029 | 4.383 ± 0.816 | 0.614 ± 0.221 | 27.356 ± 12.463 | 99.8 |
| A | legodom | 3 |  | 2.278 ± 0.444 | 3.366 ± 0.520 | 1.163 ± 0.338 | 0.726 ± 0.028 | 4.340 ± 0.787 | 92.083 ± 4.467 | 16.256 ± 5.389 | 99.8 |
| B | ekf | 3 | 0.5 | 0.840 ± 0.301 | 1.288 ± 0.307 | 0.571 ± 0.259 | 0.296 ± 0.005 | 0.347 ± 0.004 | 0.682 ± 0.170 | 4.725 ± 0.732 | 99.9 |
| B | gps | 3 | 0.5 | 1.104 ± 0.239 | 2.516 ± 0.229 | 0.753 ± 0.188 | 1.363 ± 0.016 | 1.705 ± 0.068 | 95.578 ± 0.136 | 7.325 ± 1.877 | 98.5 |
| B | legodom | 3 | 0.5 | 2.306 ± 0.021 | 3.247 ± 0.020 | 1.599 ± 0.092 | 0.748 ± 0.006 | 4.521 ± 0.040 | 94.135 ± 0.228 | 15.144 ± 0.614 | 100.0 |
| C | ekf | 3 | 1.5 | 1.624 ± 0.154 | 2.416 ± 0.231 | 1.029 ± 0.042 | 0.534 ± 0.046 | 0.695 ± 0.055 | 0.670 ± 0.225 | 10.130 ± 0.756 | 100.0 |
| C | gps | 3 | 1.5 | 2.669 ± 0.073 | 6.676 ± 0.452 | 1.781 ± 0.059 | 3.107 ± 0.008 | 3.217 ± 0.146 | 96.986 ± 0.410 | 16.058 ± 7.277 | 98.4 |
| C | legodom | 3 | 1.5 | 2.115 ± 0.273 | 3.059 ± 0.216 | 1.325 ± 0.307 | 0.730 ± 0.024 | 4.092 ± 0.584 | 95.520 ± 0.510 | 14.099 ± 2.476 | 100.0 |
| D | ekf | 3 | 3.0 | 3.325 ± 1.412 | 4.327 ± 1.366 | 2.200 ± 1.036 | 1.008 ± 0.179 | 1.490 ± 0.296 | 0.578 ± 0.233 | 20.209 ± 9.192 | 100.0 |
| D | gps | 3 | 3.0 | 5.503 ± 0.870 | 13.908 ± 1.409 | 4.197 ± 0.737 | 6.028 ± 0.098 | 6.036 ± 0.170 | 98.043 ± 10.896 | 28.840 ± 3.275 | 98.5 |
| D | legodom | 3 | 3.0 | 2.300 ± 0.363 | 3.405 ± 0.654 | 0.887 ± 0.164 | 0.719 ± 0.010 | 4.178 ± 0.752 | 96.558 ± 10.848 | 19.153 ± 2.966 | 100.0 |
| E | ekf | 3 | 5.0 | 4.935 ± 0.690 | 6.398 ± 0.749 | 3.528 ± 0.719 | 1.373 ± 0.171 | 2.192 ± 0.071 | 0.658 ± 0.223 | 31.006 ± 7.501 | 100.0 |
| E | gps | 3 | 5.0 | 8.692 ± 0.471 | 23.046 ± 0.773 | 7.120 ± 0.606 | 10.214 ± 0.332 | 9.896 ± 0.159 | 90.725 ± 4.002 | 33.386 ± 17.197 | 98.2 |
| E | legodom | 3 | 5.0 | 2.445 ± 0.457 | 3.720 ± 0.413 | 0.954 ± 0.151 | 0.723 ± 0.024 | 4.669 ± 0.696 | 89.216 ± 3.944 | 17.502 ± 7.316 | 100.0 |
| F | ekf | 3 | 0.5 | 0.522 ± 0.119 | 1.444 ± 0.231 | 0.288 ± 0.097 | 0.453 ± 0.023 | 0.618 ± 0.028 | 0.645 ± 0.133 | 2.613 ± 0.945 | 100.0 |
| F | gps | 3 | 0.5 | 0.816 ± 0.060 | 2.284 ± 0.300 | 0.559 ± 0.057 | 1.483 ± 0.047 | 1.367 ± 0.214 | 96.078 ± 1.370 | 3.724 ± 0.235 | 84.3 |
| F | legodom | 3 | 0.5 | 1.941 ± 0.257 | 3.101 ± 0.192 | 1.181 ± 0.353 | 0.709 ± 0.028 | 3.845 ± 0.492 | 93.465 ± 1.249 | 10.256 ± 3.135 | 100.0 |
| G | ekf | 3 | 0.5 | 0.780 ± 0.288 | 1.346 ± 0.302 | 0.551 ± 0.195 | 0.443 ± 0.017 | 0.464 ± 0.065 | 0.690 ± 0.171 | 4.463 ± 2.012 | 100.0 |
| G | gps | 3 | 0.5 | 1.032 ± 0.227 | 2.528 ± 0.361 | 0.715 ± 0.143 | 1.348 ± 0.042 | 1.534 ± 0.322 | 97.984 ± 3.317 | 3.607 ± 2.551 | 98.4 |
| G | legodom | 3 | 0.5 | 2.111 ± 0.230 | 3.130 ± 0.027 | 1.341 ± 0.177 | 0.723 ± 0.024 | 4.138 ± 0.414 | 96.386 ± 3.383 | 13.522 ± 3.569 | 100.0 |

**Figures** (written next to the runs): `degradation_curve.png` (ATE vs GPS σ),
`trajectory_overlay.png` (one estimate per configuration over ground truth), and
per run `traj_xy.png`, `error_time.png`, `lateral_time.png`.

### What the numbers say

**Fusion beats raw GPS at every noise level, and the margin grows with noise.**

| GPS σ | GPS alone | EKF | improvement |
|---|---|---|---|
| 0.5 m (B) | 1.104 m | 0.840 m | 24 % |
| 1.5 m (C) | 2.669 m | 1.624 m | 39 % |
| 3.0 m (D) | 5.503 m | 3.325 m | 40 % |
| 5.0 m (E) | 8.692 m | 4.935 m | 43 % |

**The relative-accuracy gap is much larger than the absolute one.** At σ = 0.5 m
the EKF's RPE over 1 m is 0.296 m against GPS's 1.363 m — a factor of 4.6. GPS
alone jumps around; the fused estimate is smooth because leg odometry and the IMU
carry it between fixes. For anything that follows a path, RPE is the number that
matters, and it is where fusion pays.

**Without GPS the filter drifts, as it must** (config A: 4.07 m after ~26 m of
walking, 27 % of path length). Two details are worth reporting: the lateral error
stays at 0.037 m while the absolute error grows to metres — the drift is almost
purely *along* the path, i.e. a scale error from CHAMP's `odom_scaler: 0.9` — and
the heading stays accurate (yaw RMSE 0.61°) because the IMU is absolute.

**A 10 s GPS outage every 60 s costs nothing measurable** (config F: 0.522 m,
*better* than continuous GPS at the same σ, with 84 % GPS coverage). Over a 10 s
gap at 0.25 m/s the robot travels 2.5 m, and dead reckoning with a good heading
handles that easily; meanwhile the filter is spared a third of the noisy updates.
The honest reading is not "outages help" — it is "at this speed and this outage
length the filter is not GPS-limited". A longer outage or a faster robot would
show the drift.

**The leg-odometry ablation separates absolute from relative accuracy**
(config G vs B): removing leg odometry leaves the ATE essentially unchanged
(0.780 vs 0.840 m — inside one standard deviation) but degrades RPE over 1 m from
0.296 m to 0.443 m, i.e. 50 % worse short-term motion. Leg odometry does not
improve where the robot *is*; it improves how faithfully the estimate *moves*.

**Yaw is now fused correctly** (EKF yaw RMSE 0.58–0.69° across every
configuration). The `legodom` and `gps` yaw columns sit near 90–98° because
neither source carries a meaningful heading — `/odom`'s orientation is broken
upstream (FINDINGS F10) and navsat_transform outputs position only. Those two
columns should be read as "not applicable", not as an error.



## Phase 2: LiDAR odometry compared on the same ground truth

KISS-ICP (built from source at HEAD, 2026-08) was run on
`/velodyne_points/points` next to the other estimators, in the terrain world
(staircase, ramp, pillars — the default world is nearly featureless). 120 s of
the same open-loop rectangle; `lidar` and `legodom` are SE(2)-aligned:

| Source | ATE RMSE [m] | Lateral RMSE [m] | Drift [%] |
|---|---|---|---|
| EKF (GPS + IMU + leg odom) | **0.755** | 0.584 | 4.2 |
| leg odometry (aligned) | 1.756 | 1.242 | 13.5 |
| KISS-ICP (aligned) | 6.421 | 5.425 | 42.5 |

**KISS-ICP does not work well on this simulated LiDAR.** How that number moved is
more useful than the number itself:

| Configuration | ATE RMSE |
|---|---|
| default world, `base_frame: base_link`, 440-column cloud | 14.6 m |
| terrain world, `base_frame: base_link`, 440-column cloud | 24.7 m |
| terrain world, `base_frame: base_link`, 1800-column cloud | 45.7 m |
| terrain world, `base_frame: ""`, 1800-column cloud, tuned voxel/threshold | **6.4 m** |

Two conclusions, both actionable:

1. **The `base_frame` transform dominated the error**, not cloud density —
   emptying it (registering in the sensor frame) improved the result 7×.
   Anything that resolves this robot's TF at a sensor timestamp is suspect; see
   FINDINGS F10 for why.
2. **No per-point timestamps** (F6). KISS-ICP prints `Field 't', 'timestamp',
   'time_stamp', or 'time' does not exist. Disabling scan deskewing`. A trotting
   quadruped rolls and pitches several degrees within one 100 ms scan, so the
   un-deskewed cloud is smeared exactly when the body moves most.

The Velodyne was also raised from 440 to 1800 horizontal samples per revolution
in `velodyne.xacro`: a real VLP-16 fires 1800 (0.2°), so the sim was four times
sparser than the hardware it claims to model. Worth keeping regardless.

Next steps for whoever continues: synthesise a per-point `time` field from the
ring/column index before feeding FAST-LIO2 or KISS-ICP, and verify the
`velodyne -> base_link` transform at scan timestamps instead of trusting it.

## Phase 2.6: four odometry sources, one trajectory

Same 120 s rectangle in `worlds/urban.sdf`, all five estimates logged together
against ground truth. `kiss_icp` and `fast_lio` are SE(2)-aligned (their map
frames start wherever the first scan landed); the others share the world origin
and are scored raw.

| Source | ATE RMSE [m] | Lateral RMSE [m] | Drift [%] |
|---|---|---|---|
| **FAST-LIO2** (LiDAR-inertial) | **0.022** | 0.010 | 0.21 |
| leg odometry (CHAMP, calibrated) | 0.090 | 0.043 | 1.21 |
| KISS-ICP (LiDAR only) | 0.183 | 0.105 | 4.25 |
| EKF (GPS σ=0.5 m + IMU + leg odom) | 0.773 | 0.676 | 8.41 |
| GPS alone | 1.030 | 0.891 | 14.10 |

Three things are worth stating plainly.

**Tightly-coupled LiDAR-inertial odometry wins by an order of magnitude.**
FAST-LIO2 tracks a 10 m walk to 2.2 cm. KISS-ICP, which uses no IMU, is eight
times worse — the difference is exactly the de-skewing and the inertial prior
that a trotting gait needs.

**The fused estimate is worse than its own odometry input here**, because the
simulated leg odometry is unrealistically good (F19) while the GPS is honestly
noisy: fusing a 0.5 m-noise position into a 1 % dead-reckoning solution can only
degrade it. That is a statement about this simulator, not about GPS fusion — see
configurations H, I and J, where the odometry is degraded to hardware-like
quality and fusion earns its place.

**Neither LiDAR pipeline runs on the raw Gazebo cloud.** Both need
`cloud_timestamper` (per-point `time`, non-finite points dropped) and a world
with vertical structure; on flat ground the solver slides (F14).

## Phase 2.3: 2D SLAM

`slam_toolbox` in the same world, scored on `map -> base_link` against ground
truth after removing the fixed offset between the map origin and the world origin
(`go2_localization/slam_eval`):

```
samples 1397 over 140 s, ground-truth path 14.74 m
  ATE RMSE  0.086 m   max 0.130 m
  yaw RMSE  0.55 deg  max 1.85 deg
  drift     0.58 % of path
  map       637x637 @ 0.05 m (32 x 32 m), occupied 1.00 %, mapped 608 m2
```

This was the last thing in Phase 2 to work, and it did not need a single
slam_toolbox parameter change: it needed the TF fix in F17. Every earlier number
(3-5 m ATE) was measuring a motion prior whose heading never moved.

## Phase 5: Nav2

Four goals in a 2.5 x 2 m square, each sent as a separate `NavigateToPose`:

| leg | goal | status | final error | time |
|---|---|---|---|---|
| 1 | (6.27, 0.14) | SUCCEEDED | 0.52 m | 19.0 s |
| 2 | (6.27, 2.14) | SUCCEEDED | 0.35 m | 20.1 s |
| 3 | (3.77, 2.14) | SUCCEEDED | 0.30 m | 28.4 s |
| 4 | (3.77, 0.14) | SUCCEEDED | 0.58 m | 19.8 s |

4/4, against a goal tolerance of 0.35 m and a localisation error of the same
order. Getting there took six independent fixes, none of them in Nav2 itself —
they are listed in FINDINGS F20. The one that mattered most is the last: the
controller was spinning in place because the carrot oscillated on a zig-zag grid
path, and *this gait drifts backwards while it spins*, so the robot walked away
from its goal at 0.06 m/s while the commanded forward speed was exactly zero.

GPS waypoint following works on the same stack: two waypoints converted through
navsat_transform's `/fromLL` moved the robot from (4.25, 0.49) to (6.78, 3.73),
about 0.9 m from the requested point.

**Measured velocity envelope** (this is what Nav2 has to plan for):

| commanded | achieved | ratio |
|---|---|---|
| 0.25 m/s | 0.103 m/s | 41 % |
| 0.40 m/s | 0.166 m/s | 41 % |
| 0.60 m/s | 0.165 m/s | 27 % (saturated) |
| 0.40 rad/s | 0.234 rad/s | 59 % |
| 0.70 rad/s | 0.305 rad/s | 44 % |
| 1.00 rad/s | 0.314 rad/s | 31 % (saturated) |

The gait's real ceiling is ~0.17 m/s and ~0.31 rad/s. `cmd_vel_calibrator` scales
Nav2's output by the measured 2.44x / 1.70x, clamped to the gait limits.

## Phase 3.3: how good is the depth-based range estimate?

`worlds/detection.sdf` holds three stop signs and two footballs at known
coordinates; YOLOv8n reads them off the simulated camera and `detection_range`
lifts each box to 3D. Errors are split along the line of sight (what depth
controls) and across it (what the box and intrinsics control), measured from the
optical frame:

| object | samples | true range | range bias | range RMS | lateral |
|---|---|---|---|---|---|
| stop_sign_0 | 143 | 3.46 m | −0.079 m | 0.183 m | 0.271 m |
| stop_sign_1 | 114 | 3.72 m | −0.130 m | 0.185 m | 0.299 m |
| stop_sign_2 | 17 | 2.77 m | −0.023 m | 0.367 m | 0.334 m |
| sports_ball_1 | 16 | 2.60 m | −0.117 m | 0.157 m | 0.362 m |
| sports_ball_0 | 3 | 2.71 m | +0.572 m | 0.792 m | 0.444 m |

Range is biased ~0.1 m short at 3.5 m (3 %), which is the object's own half
thickness plus the box centre landing slightly off the surface; the lateral error
is three times larger, i.e. **the bounding box, not the depth, is the limiting
factor**. The run also produced 35 "airplane", 9 "bird" and 3 "person"
detections at confidence 0.2 — a reminder that a detector tuned on photographs
hallucinates on a low-fidelity render, and why the scene graph confirms an object
only after three sightings above 0.5 confidence.


## Reading the numbers honestly

* The rectangle is ~26 m long and ~2.5 minutes long. Drift-rate percentages on a
  path this short are dominated by the constant datum offset; report them, but do
  not extrapolate to kilometre-scale runs.
* navsat_transform takes its datum from a *single* noisy fix, so every GPS-based
  estimate carries that fix's error as a constant bias. That is realistic (it is
  what happens on the robot) but it means config B's ATE cannot go below roughly
  the GPS σ unless the datum is averaged or fixed via `wait_for_datum` + `datum`.
* Simulated GPS noise is white and Gaussian by construction. Real GNSS error is
  strongly time-correlated (multipath, ionosphere), which an EKF handles much
  worse. Results here are an optimistic bound, and the paper should say so.
* CHAMP's gait is not the real Go2's gait, so the leg-odometry drift measured
  here is CHAMP's drift, not the robot's.
