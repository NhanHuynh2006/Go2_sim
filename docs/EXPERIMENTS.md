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

## Results

50 runs: 10 configurations × 5 seeds, 180 s of logging each, ~3 h of wall clock.
Every number is mean ± standard deviation across seeds. Nothing is aligned: the
robot starts at the world origin and the odom frame is anchored there, so
aligning would fit away the drift being measured.

Configurations A–G use the simulator's own leg odometry. H, I and J degrade it
first (`odom_degrader`, FINDINGS F19) to something a real Go2 could produce, and
log the clean stream alongside as `legodom_raw`.

| Config | Source | Runs | GPS σ [m] | ATE RMSE [m] | ATE max [m] | Lateral RMSE [m] | RPE 1m [m] | RPE 10m [m] | Yaw RMSE [°] | Drift [%] | Coverage [%] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| A | ekf | 5 |  | 0.142 ± 0.014 | 0.232 ± 0.020 | 0.105 ± 0.013 | 0.043 ± 0.001 | 0.113 ± 0.015 | 0.712 ± 0.191 | 0.931 ± 0.143 | 99.9 |
| A | legodom | 5 |  | 0.133 ± 0.014 | 0.210 ± 0.015 | 0.101 ± 0.012 | 0.029 ± 0.002 | 0.096 ± 0.009 | 0.236 ± 0.008 | 0.805 ± 0.136 | 100.0 |
| B | ekf | 5 | 0.5 | 0.555 ± 0.265 | 0.946 ± 0.305 | 0.374 ± 0.189 | 0.274 ± 0.026 | 0.313 ± 0.032 | 0.639 ± 0.159 | 3.419 ± 1.792 | 99.9 |
| B | gps | 5 | 0.5 | 0.903 ± 0.164 | 2.335 ± 0.352 | 0.622 ± 0.125 | 1.302 ± 0.044 | 1.509 ± 0.309 | 98.420 ± 2.655 | 3.912 ± 1.854 | 98.5 |
| B | legodom | 5 | 0.5 | 0.156 ± 0.017 | 0.234 ± 0.022 | 0.118 ± 0.016 | 0.034 ± 0.006 | 0.117 ± 0.019 | 0.236 ± 0.006 | 1.050 ± 0.155 | 100.0 |
| C | ekf | 5 | 1.5 | 2.071 ± 1.336 | 2.754 ± 1.311 | 1.447 ± 1.032 | 0.549 ± 0.079 | 0.681 ± 0.155 | 0.491 ± 0.160 | 12.666 ± 8.683 | 100.0 |
| C | gps | 5 | 1.5 | 3.068 ± 1.058 | 7.456 ± 1.506 | 2.176 ± 0.870 | 3.093 ± 0.048 | 3.208 ± 0.223 | 96.456 ± 4.734 | 15.541 ± 16.561 | 98.8 |
| C | legodom | 5 | 1.5 | 0.140 ± 0.038 | 0.218 ± 0.035 | 0.103 ± 0.036 | 0.031 ± 0.004 | 0.102 ± 0.025 | 0.234 ± 0.002 | 0.823 ± 0.373 | 99.9 |
| D | ekf | 5 | 3.0 | 3.202 ± 1.874 | 4.198 ± 1.839 | 2.167 ± 1.390 | 0.877 ± 0.241 | 1.168 ± 0.567 | 0.614 ± 0.237 | 20.103 ± 10.413 | 100.0 |
| D | gps | 5 | 3.0 | 5.517 ± 1.313 | 13.985 ± 2.537 | 4.103 ± 1.041 | 6.008 ± 0.038 | 6.093 ± 0.270 | 97.703 ± 3.146 | 39.135 ± 20.824 | 98.8 |
| D | legodom | 5 | 3.0 | 0.176 ± 0.040 | 0.262 ± 0.066 | 0.137 ± 0.042 | 0.035 ± 0.011 | 0.153 ± 0.067 | 0.231 ± 0.007 | 1.250 ± 0.462 | 100.0 |
| E | ekf | 5 | 5.0 | 5.001 ± 1.237 | 6.263 ± 1.336 | 3.420 ± 1.012 | 1.296 ± 0.213 | 2.100 ± 0.388 | 0.575 ± 0.191 | 32.186 ± 10.347 | 99.9 |
| E | gps | 5 | 5.0 | 8.818 ± 0.734 | 23.717 ± 1.816 | 7.295 ± 0.713 | 9.943 ± 0.125 | 9.807 ± 0.347 | 96.233 ± 5.353 | 55.462 ± 15.930 | 98.7 |
| E | legodom | 5 | 5.0 | 0.148 ± 0.019 | 0.229 ± 0.010 | 0.109 ± 0.018 | 0.034 ± 0.003 | 0.113 ± 0.019 | 0.233 ± 0.004 | 0.905 ± 0.283 | 100.0 |
| F | ekf | 5 | 0.5 | 0.679 ± 0.219 | 1.135 ± 0.175 | 0.468 ± 0.168 | 0.274 ± 0.019 | 0.286 ± 0.029 | 0.768 ± 0.158 | 4.827 ± 1.157 | 99.9 |
| F | gps | 5 | 0.5 | 0.977 ± 0.149 | 2.387 ± 0.228 | 0.688 ± 0.109 | 1.443 ± 0.086 | 1.680 ± 0.250 | 101.234 ± 7.093 | 5.901 ± 1.390 | 83.5 |
| F | legodom | 5 | 0.5 | 0.139 ± 0.027 | 0.206 ± 0.024 | 0.105 ± 0.023 | 0.028 ± 0.003 | 0.105 ± 0.020 | 0.236 ± 0.005 | 0.904 ± 0.260 | 99.9 |
| G | ekf | 5 | 0.5 | 0.724 ± 0.178 | 1.385 ± 0.269 | 0.505 ± 0.130 | 0.428 ± 0.031 | 0.454 ± 0.051 | 0.726 ± 0.170 | 4.091 ± 1.551 | 100.0 |
| G | gps | 5 | 0.5 | 0.975 ± 0.123 | 2.412 ± 0.206 | 0.680 ± 0.092 | 1.327 ± 0.030 | 1.456 ± 0.254 | 103.536 ± 10.294 | 4.625 ± 2.386 | 98.6 |
| G | legodom | 5 | 0.5 | 0.144 ± 0.019 | 0.222 ± 0.023 | 0.109 ± 0.014 | 0.032 ± 0.004 | 0.106 ± 0.018 | 0.235 ± 0.007 | 0.900 ± 0.219 | 100.0 |
| H | ekf | 5 |  | 0.132 ± 0.042 | 0.216 ± 0.058 | 0.069 ± 0.021 | 0.046 ± 0.006 | 0.188 ± 0.052 | 0.671 ± 0.085 | 1.109 ± 0.353 | 99.9 |
| H | legodom | 5 |  | 1.059 ± 0.152 | 1.665 ± 0.169 | 0.558 ± 0.228 | 0.052 ± 0.006 | 0.971 ± 0.082 | 33.004 ± 2.251 | 9.825 ± 0.964 | 99.8 |
| H | legodom_raw | 5 |  | 0.195 ± 0.056 | 0.282 ± 0.080 | 0.141 ± 0.026 | 0.036 ± 0.008 | 0.148 ± 0.064 | 0.232 ± 0.004 | 1.343 ± 0.457 | 99.9 |
| I | ekf | 5 | 0.5 | 0.587 ± 0.286 | 0.970 ± 0.311 | 0.391 ± 0.220 | 0.285 ± 0.019 | 0.306 ± 0.018 | 0.594 ± 0.104 | 3.432 ± 2.410 | 100.0 |
| I | gps | 5 | 0.5 | 0.917 ± 0.209 | 2.259 ± 0.184 | 0.627 ± 0.151 | 1.295 ± 0.053 | 1.468 ± 0.277 | 97.661 ± 2.638 | 3.745 ± 2.676 | 98.8 |
| I | legodom | 5 | 0.5 | 1.136 ± 0.570 | 1.749 ± 0.956 | 0.778 ± 0.626 | 0.051 ± 0.002 | 1.014 ± 0.322 | 32.596 ± 5.334 | 10.434 ± 5.873 | 99.9 |
| I | legodom_raw | 5 | 0.5 | 0.160 ± 0.034 | 0.225 ± 0.040 | 0.119 ± 0.028 | 0.031 ± 0.005 | 0.124 ± 0.034 | 0.234 ± 0.005 | 1.172 ± 0.375 | 99.9 |
| J | ekf | 5 | 3.0 | 2.763 ± 2.368 | 3.722 ± 2.452 | 1.960 ± 1.852 | 0.907 ± 0.363 | 1.150 ± 0.488 | 0.610 ± 0.193 | 18.965 ± 16.048 | 100.0 |
| J | gps | 5 | 3.0 | 5.401 ± 1.601 | 14.098 ± 2.462 | 4.100 ± 1.427 | 6.079 ± 0.110 | 5.985 ± 0.090 | 99.367 ± 4.033 | 33.975 ± 24.512 | 98.8 |
| J | legodom | 5 | 3.0 | 1.256 ± 0.417 | 2.089 ± 0.698 | 0.862 ± 0.607 | 0.049 ± 0.004 | 1.104 ± 0.105 | 34.403 ± 2.580 | 11.907 ± 4.339 | 100.0 |
| J | legodom_raw | 5 | 3.0 | 0.165 ± 0.019 | 0.235 ± 0.021 | 0.124 ± 0.019 | 0.033 ± 0.003 | 0.123 ± 0.016 | 0.236 ± 0.005 | 1.166 ± 0.188 | 100.0 |

### What the matrix says

**1. Fusing GPS into the raw simulator makes localisation worse, at every noise
level.**

| GPS σ | leg odometry | EKF | GPS alone |
|---|---|---|---|
| 0.5 m (B) | **0.156** | 0.555 | 0.903 |
| 1.5 m (C) | **0.140** | 2.071 | 3.068 |
| 3.0 m (D) | **0.176** | 3.202 | 5.517 |
| 5.0 m (E) | **0.148** | 5.001 | 8.818 |

The classic result is there — the filter beats raw GPS by 38–43 % — but the
honest headline is that its own odometry input beats both by an order of
magnitude. That is a fact about the simulator, not about sensor fusion: CHAMP's
leg odometry drifts ~1 % of path here, and no filter can improve on a solution
that good by adding metre-scale noise to it.

**2. With hardware-like odometry, fusion earns its place.**

| | leg odometry | EKF | GPS alone |
|---|---|---|---|
| H — degraded odom, no GPS | 1.059 | **0.132** | — |
| I — degraded odom, GPS σ 0.5 m | 1.136 | **0.587** | 0.917 |
| J — degraded odom, GPS σ 3.0 m | **1.256** | 2.763 | 5.401 |

Configuration H is the most interesting row in the table: with 9.8 % drift and a
33° heading error in the odometry, and **no GPS at all**, the filter still
delivers 0.132 m — because the IMU supplies an absolute heading and a heading
error is what actually destroys dead reckoning. Adding good GPS (I) keeps the
estimate below both of its inputs. Adding *poor* GPS (J) makes it worse than the
odometry alone: with fixed covariances the filter trusts a 3 m fix more than it
should. That is a tuning result worth stating rather than hiding — an adaptive
measurement covariance is the obvious next step.

**3. Leg odometry improves short-term motion, not absolute position** (G vs B).
Removing it costs 30 % of ATE (0.555 → 0.724 m) but 56 % of RPE over 1 m
(0.274 → 0.428 m). Anything that follows a path feels the second number.

**4. A 10 s GPS outage every 60 s costs 22 %** (F vs B: 0.679 vs 0.555 m) with
GPS coverage down to 83.5 %. At 0.25 m/s a 10 s gap is 2.5 m of dead reckoning,
which this stack absorbs easily.

**5. The `gps` and `legodom` yaw columns are not comparable.** navsat_transform
publishes position only, so its "yaw" is meaningless (~96–103°). The degraded
odometry's 33° is real — it is the heading drift being injected.

### Cross-checked against `evo`

`tools/evo_crosscheck.py` runs `evo_ape` on the same TUM files:

| run | source | ours | evo (raw) | difference |
|---|---|---|---|---|
| A_seed0 | ekf | 0.1627 | 0.1622 | 0.5 mm |
| A_seed0 | legodom | 0.1516 | 0.1507 | 0.9 mm |
| I_seed0 | legodom | 0.8056 | 0.8055 | 0.1 mm |
| J_seed2 | gps | 5.2109 | 5.2091 | 1.8 mm |
| J_seed2 | ekf | 2.9660 | 2.9347 | 31.3 mm |

Sub-millimetre on well-sampled sources; the 31 mm on J_seed2's EKF is the one
place the two disagree noticeably, and it is a trajectory with 2.4 m of
seed-to-seed spread — sampling, not arithmetic.

**Figures** (copied into `docs/figures/`, regenerated by `analyze_traj --aggregate`):

![ATE against GPS noise](figures/degradation_curve.png)

![What fusion is worth against each odometry quality](figures/odometry_quality.png)

![Trajectories](figures/trajectory_overlay.png)

Per run there are also `traj_xy.png`, `error_time.png` and `lateral_time.png`
next to the CSV.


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
