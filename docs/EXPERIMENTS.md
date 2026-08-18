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

## Phase 2 (updated): LiDAR odometry and 2D SLAM, measured after the TF fixes

Same ground truth, same open-loop rectangle, in `worlds/urban.sdf`.

| Source | ATE RMSE [m] | Yaw RMSE [deg] | Drift [%] | Notes |
|---|---|---|---|---|
| KISS-ICP (3D, timestamped + filtered cloud) | **0.24** | — | 0.74 | two runs: 0.239, 0.256 |
| leg odometry (after F11 + F13) | 0.98 | — | 4.7 | SE(2)-aligned |
| slam_toolbox (2D, our scan converter) | 3.1 – 5.2 | 3.8 – 15.5 | 24 – 40 | still failing, see below |

**3D works and is the best estimator on this robot** — better than the GPS-fused
EKF (0.76 m) and four times better than leg odometry. Getting there required
three fixes, all in F14: filter the 48 % non-finite points Gazebo emits,
synthesise the per-point `time` field from azimuth, and give the world vertical
structure (a flat scene leaves x, y and yaw unobservable and the solver
teleports).

**2D SLAM does not work yet.** Its estimate now rotates (F12 restored the body
attitude to TF) and its yaw is reasonable, but the position still diverges to
3-5 m. What is already ruled out: the scan itself (720 bins, 100 % valid returns,
walls visible to 25.8 m), the QoS path, the map frame convention (the map origin
is the robot's pose at SLAM start, so scores are computed after a rigid SE(2)
alignment on the first sample), the odometry scale (F13) and duplicate
`map -> odom` publishers. What is left to check: whether slam_toolbox's remaining
prior — `odom -> base_link`, which still routes through CHAMP's
`footprint_to_odom_ekf` and its broken yaw (F10) — is good enough for scan
matching, and whether the 0.5 deg / 30 m scan needs a finer angular resolution.

## Phase 5: Nav2

After the two bringup fixes in F15 the stack activates cleanly and navigation
runs end to end: the goal is accepted, a path is planned, and the robot walks
7.3 m under Nav2 control. It does **not** reach the goal — it passes within
1.81 m and then overshoots to 4.54 m before the action returns. That is a
controller-tuning problem on a robot whose commanded and actual turn rates differ
by 40 % (0.4 rad/s commanded, ~0.25 rad/s achieved), not a bringup problem.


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
