#!/usr/bin/env python3
"""Turn logged runs into the numbers and figures that go in the paper.

    # one run
    ros2 run go2_localization analyze_traj ~/go2_experiments/B_sigma0.5_seed0

    # every run under a directory, grouped by config -> mean +/- std table
    ros2 run go2_localization analyze_traj ~/go2_experiments --aggregate

Per run it writes metrics.json, traj_xy.png, error_time.png, lateral_time.png.
In aggregate mode it also writes results_table.md, results_table.csv,
degradation_curve.png and trajectory_overlay.png in the parent directory.
"""

import argparse
import glob
import json
import os
from collections import defaultdict

import numpy as np

try:                                     # works both as a ROS entry point and standalone
    from go2_localization import traj_metrics as tm
except ImportError:                      # pragma: no cover
    import traj_metrics as tm

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


# Nothing is aligned by default any more. The robot spawns at the world origin
# and the odom frame is anchored there, so leg odometry and ground truth already
# share an origin: aligning them would fit away exactly the drift the experiment
# is trying to measure. (It was needed only while the odometry was broken and its
# frames were meaningless - FINDINGS F17.) Pass --align legodom to restore the
# old behaviour, or use it for a source with no absolute reference, such as
# KISS-ICP, whose map frame starts wherever the first scan happened to be.
DEFAULT_ALIGN = ()


def find_runs(root):
    if os.path.isfile(os.path.join(root, 'traj.csv')):
        return [root]
    return sorted(os.path.dirname(p) for p in
                  glob.glob(os.path.join(root, '**', 'traj.csv'), recursive=True))


def run_config(run_dir):
    path = os.path.join(run_dir, 'config.json')
    if os.path.exists(path):
        with open(path) as f:
            return json.load(f)
    name = os.path.basename(run_dir)
    return {'config': name.split('_seed')[0], 'name': name}


def analyze_run(run_dir, align_labels, make_plots=True):
    cols = tm.load_csv(os.path.join(run_dir, 'traj.csv'))
    cfg = run_config(run_dir)
    results = {'run_dir': run_dir, 'config': cfg, 'sources': {}}

    for label in tm.sources(cols):
        res = tm.evaluate(cols, label, align=(label in align_labels))
        series = res.pop('series', None)
        results['sources'][label] = res
        if make_plots and series is not None:
            results['sources'][label]['_series'] = series

    with open(os.path.join(run_dir, 'metrics.json'), 'w') as f:
        json.dump({k: (v if k != 'sources' else
                       {sk: {kk: vv for kk, vv in sv.items() if not kk.startswith('_')}
                        for sk, sv in v.items()})
                   for k, v in results.items()}, f, indent=2)

    if make_plots:
        plot_run(run_dir, results)
    return results


def plot_run(run_dir, results):
    srcs = {k: v for k, v in results['sources'].items() if '_series' in v}
    if not srcs:
        return
    name = results['config'].get('name', os.path.basename(run_dir))

    fig, ax = plt.subplots(figsize=(6.5, 6))
    first = next(iter(srcs.values()))['_series']
    ax.plot(first['gt_xy'][:, 0], first['gt_xy'][:, 1], 'k-', lw=2, label='ground truth')
    for label, res in srcs.items():
        s = res['_series']
        ax.plot(s['est_xy'][:, 0], s['est_xy'][:, 1], lw=1.2,
                label=f'{label} (ATE {res["ate"]["rmse"]:.2f} m)')
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title(f'Trajectory — {name}')
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(run_dir, 'traj_xy.png'), dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 3.5))
    for label, res in srcs.items():
        s = res['_series']
        ax.plot(s['t'] - s['t'][0], s['ate'], lw=1.0, label=label)
    ax.set_xlabel('t [s]')
    ax.set_ylabel('absolute position error [m]')
    ax.set_title(f'Error vs time — {name}')
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(run_dir, 'error_time.png'), dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 3.5))
    for label, res in srcs.items():
        s = res['_series']
        ax.plot(s['t'] - s['t'][0], s['lateral'], lw=1.0, label=label)
    ax.axhline(0.0, color='k', lw=0.8)
    ax.set_xlabel('t [s]')
    ax.set_ylabel('signed lateral error [m]')
    ax.set_title(f'Frenet lateral error — {name}')
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(run_dir, 'lateral_time.png'), dpi=150)
    plt.close(fig)


def aggregate(root, runs, results, primary='ekf'):
    groups = defaultdict(list)
    for res in results:
        groups[res['config'].get('config', 'unknown')].append(res)

    rows = []
    for cfg_id in sorted(groups):
        members = groups[cfg_id]
        cfg = members[0]['config']
        for label in sorted({s for m in members for s in m['sources']}):
            vals = defaultdict(list)
            for m in members:
                r = m['sources'].get(label)
                if not r or 'ate' not in r:
                    continue
                vals['ate_rmse'].append(r['ate']['rmse'])
                vals['ate_max'].append(r['ate']['max'])
                vals['lat_rmse'].append(r['frenet']['lat_rmse'])
                vals['rpe1'].append(r['rpe']['1m'].get('trans_rmse', np.nan))
                vals['rpe5'].append(r['rpe']['5m'].get('trans_rmse', np.nan))
                vals['rpe10'].append(r['rpe']['10m'].get('trans_rmse', np.nan))
                vals['yaw_rmse'].append(r['yaw']['rmse_deg'])
                vals['drift'].append(r['drift_rate_pct'])
                vals['coverage'].append(r['coverage_pct'])
            if not vals:
                continue
            row = {'config': cfg_id, 'source': label, 'runs': len(vals['ate_rmse']),
                   'gps_sigma': cfg.get('gps_sigma', ''), 'note': cfg.get('note', ''),
                   'use_leg_odom': cfg.get('use_leg_odom', True),
                   'degrade_odom': bool(cfg.get('degrade_odom', False)),
                   'dropout': bool(cfg.get('launch_args', {}).get('gps_dropout',
                                                                  'false') == 'true')}
            for k, v in vals.items():
                row[f'{k}_mean'] = float(np.nanmean(v))
                row[f'{k}_std'] = float(np.nanstd(v))
            rows.append(row)

    _write_table(root, rows, primary)
    _plot_degradation(root, rows, primary)
    _plot_odom_quality(root, rows)
    _plot_overlay(root, results, primary)
    return rows


def _write_table(root, rows, primary):
    csv_path = os.path.join(root, 'results_table.csv')
    keys = list(rows[0].keys()) if rows else []
    with open(csv_path, 'w') as f:
        f.write(','.join(keys) + '\n')
        for r in rows:
            f.write(','.join(str(r.get(k, '')) for k in keys) + '\n')

    md = ['| Config | Source | Runs | GPS σ [m] | ATE RMSE [m] | ATE max [m] | '
          'Lateral RMSE [m] | RPE 1m [m] | RPE 10m [m] | Yaw RMSE [°] | Drift [%] | '
          'Coverage [%] |',
          '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        def pm(k):
            return f'{r[f"{k}_mean"]:.3f} ± {r[f"{k}_std"]:.3f}'
        md.append(
            f'| {r["config"]} | {r["source"]} | {r["runs"]} | {r["gps_sigma"]} | '
            f'{pm("ate_rmse")} | {pm("ate_max")} | {pm("lat_rmse")} | {pm("rpe1")} | '
            f'{pm("rpe10")} | {pm("yaw_rmse")} | {pm("drift")} | '
            f'{r["coverage_mean"]:.1f} |')
    md_path = os.path.join(root, 'results_table.md')
    with open(md_path, 'w') as f:
        f.write('\n'.join(md) + '\n')
    print('\n'.join(md))
    print(f'\nwrote {md_path} and {csv_path}')


def _plot_degradation(root, rows, primary):
    # One curve, one variable: only the plain sigma sweep belongs on it — not the
    # outage config and not the no-leg-odometry ablation, which also sit at 0.5 m.
    pts = [(float(r['gps_sigma']), r['ate_rmse_mean'], r['ate_rmse_std'])
           for r in rows
           if r['source'] == primary and str(r['gps_sigma']) not in ('', 'None')
           and not r.get('dropout') and r.get('use_leg_odom', True)
           and not r.get('degrade_odom')]
    if len(pts) < 2:
        return
    pts.sort()
    sig, mean, std = map(np.array, zip(*pts))
    fig, ax = plt.subplots(figsize=(5.5, 4))
    ax.errorbar(sig, mean, yerr=std, marker='o', capsize=4, lw=1.5)
    ax.set_xlabel('GPS horizontal noise σ [m]')
    ax.set_ylabel(f'ATE RMSE of {primary} [m]')
    ax.set_title('Localization degradation vs GPS noise')
    ax.grid(alpha=0.3)
    fig.tight_layout()
    path = os.path.join(root, 'degradation_curve.png')
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f'wrote {path}')


def _plot_odom_quality(root, rows):
    """Fusion is only worth measuring against odometry a real robot could have.

    The simulator's leg odometry drifts 1 % of path; a Go2 on concrete does far
    worse. Configurations H, I and J degrade it (FINDINGS F19), so the same GPS
    noise can be compared against both odometry qualities. This is the figure
    that answers "does fusing GPS help?" — on the raw simulator it does not,
    because there is nothing to correct.
    """
    def pick(source, sigma, degraded):
        for r in rows:
            if r['source'] != source or r.get('dropout') or not r.get('use_leg_odom', True):
                continue
            if bool(r.get('degrade_odom')) != degraded:
                continue
            if str(r['gps_sigma']) in ('', 'None'):
                continue
            if abs(float(r['gps_sigma']) - sigma) < 1e-6:
                return r['ate_rmse_mean'], r['ate_rmse_std']
        return None

    sigmas = sorted({float(r['gps_sigma']) for r in rows
                     if str(r['gps_sigma']) not in ('', 'None')
                     and r.get('degrade_odom')})
    if not sigmas:
        return

    labels, groups = [], {'leg odometry': [], 'EKF (GPS + IMU + odom)': []}
    errs = {k: [] for k in groups}
    for sigma in sigmas:
        for degraded in (False, True):
            odom = pick('legodom', sigma, degraded)
            ekf = pick('ekf', sigma, degraded)
            if odom is None or ekf is None:
                continue
            labels.append(f'σ={sigma:g} m\n{"degraded" if degraded else "simulator"} odom')
            groups['leg odometry'].append(odom[0])
            errs['leg odometry'].append(odom[1])
            groups['EKF (GPS + IMU + odom)'].append(ekf[0])
            errs['EKF (GPS + IMU + odom)'].append(ekf[1])
    if not labels:
        return

    x = np.arange(len(labels))
    width = 0.38
    fig, ax = plt.subplots(figsize=(1.9 * len(labels) + 2.5, 4.2))
    for i, (name, vals) in enumerate(groups.items()):
        ax.bar(x + (i - 0.5) * width, vals, width, yerr=errs[name], capsize=4, label=name)
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel('ATE RMSE [m]')
    ax.set_title('What GPS fusion is worth, against two odometry qualities')
    ax.legend()
    ax.grid(alpha=0.3, axis='y')
    fig.tight_layout()
    path = os.path.join(root, 'odometry_quality.png')
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f'wrote {path}')


def _plot_overlay(root, results, primary):
    fig, ax = plt.subplots(figsize=(7, 6.5))
    drawn_gt = False
    seen = set()
    for res in results:
        cfg = res['config'].get('config', '?')
        if cfg in seen:
            continue
        r = res['sources'].get(primary)
        if not r or '_series' not in r:
            continue
        seen.add(cfg)
        s = r['_series']
        if not drawn_gt:
            ax.plot(s['gt_xy'][:, 0], s['gt_xy'][:, 1], 'k-', lw=2.5, label='ground truth')
            drawn_gt = True
        ax.plot(s['est_xy'][:, 0], s['est_xy'][:, 1], lw=1.2,
                label=f'{cfg} (ATE {r["ate"]["rmse"]:.2f} m)')
    if not drawn_gt:
        plt.close(fig)
        return
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title(f'{primary} trajectory across configurations')
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    path = os.path.join(root, 'trajectory_overlay.png')
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f'wrote {path}')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('path', help='a run directory, or a parent of many')
    ap.add_argument('--aggregate', action='store_true',
                    help='pool runs by config and write the paper table')
    ap.add_argument('--align', nargs='*', default=list(DEFAULT_ALIGN),
                    help=f'sources to SE(2)-align before scoring (default: {DEFAULT_ALIGN})')
    ap.add_argument('--primary', default='ekf', help='source used for the summary figures')
    ap.add_argument('--no-plots', action='store_true')
    args = ap.parse_args(argv)

    root = os.path.expanduser(args.path)
    runs = find_runs(root)
    if not runs:
        raise SystemExit(f'no traj.csv found under {root}')

    results = []
    for run in runs:
        print(f'-- {run}')
        res = analyze_run(run, set(args.align), make_plots=not args.no_plots)
        for label, r in res['sources'].items():
            if 'ate' in r:
                print(f'   {label:10s} ATE RMSE {r["ate"]["rmse"]:7.3f} m   '
                      f'lat RMSE {r["frenet"]["lat_rmse"]:6.3f} m   '
                      f'drift {r["drift_rate_pct"]:5.2f} %   '
                      f'coverage {r["coverage_pct"]:5.1f} %')
            else:
                print(f'   {label:10s} {r.get("error", "no data")}')
        results.append(res)

    if args.aggregate and len(results) > 1:
        aggregate(root, runs, results, primary=args.primary)


if __name__ == '__main__':
    main()
