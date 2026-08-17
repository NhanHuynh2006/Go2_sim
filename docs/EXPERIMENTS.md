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

Cross-check with the community-standard tool on the same files:

```bash
pip install evo --upgrade
evo_ape tum ~/go2_experiments/B_seed0/gt.tum ~/go2_experiments/B_seed0/ekf.tum -va
evo_traj tum ~/go2_experiments/B_seed0/{gt,ekf,legodom}.tum --ref=gt.tum -p --plot_mode=xy
```

## Results

<!-- RESULTS-TABLE -->
_Batch in progress — this section is filled by `analyze_traj --aggregate`._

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
