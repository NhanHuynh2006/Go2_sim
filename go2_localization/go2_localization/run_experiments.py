#!/usr/bin/env python3
"""Batch-run the experiment matrix, one clean simulation per run.

    ros2 run go2_localization run_experiments -- --configs A B C D E F G --seeds 5
    ros2 run go2_localization run_experiments -- --configs B --seeds 1 --duration 60

Each run gets a fresh Gazebo, so a crash or a leaked node cannot contaminate the
next one; the runner kills the whole process group and then sweeps by name,
because an orphaned robot_state_publisher will happily hand a stale robot
description to the next spawn (a real failure mode this suite hit).

Results land in <output-dir>/<CONFIG>_seed<N>/ ready for:

    ros2 run go2_localization analyze_traj -- <output-dir> --aggregate
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import time

import yaml
from ament_index_python.packages import get_package_share_directory

# Node/process names that must not survive between runs.
SWEEP_PATTERNS = [
    'gz sim', 'ruby.*gz sim', 'parameter_bridge', 'robot_state_publisher',
    'ekf_node', 'navsat_transform_node', 'quadruped_controller_node',
    'state_estimation_node', 'controller_manager', 'spawner',
    'gps_covariance_relay', 'ground_truth_odom', 'traj_logger', 'waypoint_driver',
    # static_transform_publisher and rviz2 outlive a SIGINT to the launch group
    # often enough to matter — a leftover TF publisher poisons the next run.
    'static_transform_publisher', 'rviz2',
]


def sweep_orphans(verbose=False, attempts=5):
    """Kill every process matching SWEEP_PATTERNS and wait until they are gone.

    pgrep + kill rather than pkill: pkill silently matched nothing in some
    environments here, and a surviving GPS node turned the no-GPS baseline run
    into a with-GPS run without any error being raised.
    """
    me = os.getpid()
    my_group = os.getpgid(me)

    def matching():
        """PIDs that match a sweep pattern, excluding us and already-dead ones.

        Zombies are skipped: a child that has exited but has not been reaped yet
        still shows up in pgrep and can never be killed, which used to make the
        sweep report a dozen 'survivors' that were not running at all.
        """
        found = {}
        for pat in SWEEP_PATTERNS:
            out = subprocess.run(['pgrep', '-f', pat],
                                 capture_output=True, text=True).stdout.split()
            for raw in out:
                pid = int(raw)
                if pid == me or pid == my_group:
                    continue
                try:
                    with open(f'/proc/{pid}/stat') as f:
                        state = f.read().rsplit(') ', 1)[1].split(' ', 1)[0]
                    if state == 'Z':
                        continue
                    with open(f'/proc/{pid}/cmdline', 'rb') as f:
                        cmd = f.read().replace(b'\x00', b' ').decode(errors='replace')
                except (FileNotFoundError, ProcessLookupError, IndexError):
                    continue
                found[pid] = cmd.strip()[:70]
        return found

    for attempt in range(attempts):
        # Reap our own children first, so their zombies stop matching.
        try:
            while os.waitpid(-1, os.WNOHANG)[0]:
                pass
        except ChildProcessError:
            pass

        survivors = matching()
        if not survivors:
            if verbose and attempt:
                print(f'   swept {attempt} round(s), clean')
            return True
        for pid in survivors:
            try:
                os.kill(pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
        time.sleep(2.0)

    left = matching()
    if not left:
        return True
    print(f'   WARNING: {len(left)} process(es) survived the sweep:')
    for pid, cmd in left.items():
        print(f'      {pid}  {cmd}')
    return False


def load_matrix(path=None):
    path = path or os.path.join(
        get_package_share_directory('go2_localization'), 'config', 'experiments.yaml')
    with open(path) as f:
        return yaml.safe_load(f)


def build_command(cfg_id, cfg, defaults, seed, run_name, output_dir, duration):
    args = {
        'headless': 'true',
        'rviz': 'false',
        'drive': 'true',
        'log': 'true',
        'run_name': run_name,
        'output_dir': output_dir,
        'log_duration': str(duration),
        'seed': str(seed),
        'use_gps': str(cfg.get('use_gps', True)).lower(),
        'use_leg_odom': str(cfg.get('use_leg_odom', True)).lower(),
        'degrade_odom': str(cfg.get('degrade_odom', False)).lower(),
        'odom_scale_error': str(cfg.get('odom_scale_error', 0.94)),
        'odom_yaw_bias': str(cfg.get('odom_yaw_bias', 0.3)),
        'odom_yaw_walk': str(cfg.get('odom_yaw_walk', 0.2)),
        'gps_sigma': str(cfg.get('gps_sigma', 0.5)),
        'gps_sigma_v': str(cfg.get('gps_sigma_v', 0.8)),
        'gps_dropout': str(cfg.get('gps_dropout', False)).lower(),
        'dropout_start': str(cfg.get('dropout_start', 30.0)),
        'dropout_duration': str(cfg.get('dropout_duration', 10.0)),
        'dropout_period': str(cfg.get('dropout_period', 60.0)),
        'pattern': str(cfg.get('pattern', defaults['pattern'])),
        'laps': str(cfg.get('laps', defaults['laps'])),
        'side_length': str(cfg.get('side_length', defaults['side_length'])),
        'short_side': str(cfg.get('short_side', defaults['short_side'])),
        'linear_speed': str(cfg.get('linear_speed', defaults['linear_speed'])),
        'angular_speed': str(cfg.get('angular_speed', defaults['angular_speed'])),
        'localization_delay': str(cfg.get('startup_delay', defaults['startup_delay'])),
        'drive_delay': str(cfg.get('drive_delay', defaults['drive_delay'])),
    }
    cmd = ['ros2', 'launch', 'go2_localization', 'go2_gps_sim.launch.py']
    cmd += [f'{k}:={v}' for k, v in args.items()]
    return cmd, args


def run_one(cmd, run_dir, timeout, log_path, verbose=True):
    """Start a run, wait for the logger to finish, then tear the whole tree down."""
    with open(log_path, 'w') as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        meta = os.path.join(run_dir, 'meta.json')
        deadline = time.time() + timeout
        while time.time() < deadline:
            if os.path.exists(meta):
                time.sleep(3.0)          # let the logger flush and exit
                break
            if proc.poll() is not None:
                break
            time.sleep(2.0)
        else:
            if verbose:
                print(f'   timeout after {timeout:.0f} s, killing run')

        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=20)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
    sweep_orphans(verbose)
    return os.path.exists(os.path.join(run_dir, 'meta.json'))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--configs', nargs='+', default=['A', 'B', 'C', 'D', 'E', 'F', 'G'])
    ap.add_argument('--seeds', type=int, default=5, help='runs per config')
    ap.add_argument('--seed-start', type=int, default=0)
    ap.add_argument('--duration', type=float, default=None, help='override logging seconds')
    ap.add_argument('--output-dir', default=os.path.expanduser('~/go2_experiments'))
    ap.add_argument('--matrix', default=None, help='alternative experiments.yaml')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--skip-existing', action='store_true',
                    help='do not re-run a config/seed that already has meta.json')
    args = ap.parse_args(argv if argv is not None else sys.argv[1:])

    matrix = load_matrix(args.matrix)
    defaults = matrix['defaults']
    duration = args.duration if args.duration is not None else defaults['duration']
    output_dir = os.path.expanduser(args.output_dir)
    os.makedirs(output_dir, exist_ok=True)
    log_dir = os.path.join(output_dir, 'launch_logs')
    os.makedirs(log_dir, exist_ok=True)

    unknown = [c for c in args.configs if c not in matrix['configs']]
    if unknown:
        raise SystemExit(f'unknown configs {unknown}; available: {sorted(matrix["configs"])}')

    jobs = [(c, s) for c in args.configs
            for s in range(args.seed_start, args.seed_start + args.seeds)]
    # startup + logging + shutdown margin, and simulation time may run slower than
    # wall-clock in headless batch mode.
    timeout = defaults['startup_delay'] + duration * 2.5 + 90.0

    print(f'{len(jobs)} runs, ~{timeout / 60:.1f} min worst case each -> {output_dir}')
    started = time.time()
    ok = failed = 0

    for i, (cfg_id, seed) in enumerate(jobs, 1):
        cfg = matrix['configs'][cfg_id]
        run_name = f'{cfg_id}_seed{seed}'
        run_dir = os.path.join(output_dir, run_name)
        cmd, launch_args = build_command(
            cfg_id, cfg, defaults, seed, run_name, output_dir, duration)

        if args.skip_existing and os.path.exists(os.path.join(run_dir, 'meta.json')):
            print(f'[{i}/{len(jobs)}] {run_name}: already done, skipping')
            ok += 1
            continue

        print(f'[{i}/{len(jobs)}] {run_name}: {cfg.get("note", "")}', flush=True)
        if args.dry_run:
            print('   ' + ' '.join(cmd))
            continue

        sweep_orphans(verbose=True)
        t0 = time.time()
        success = run_one(cmd, run_dir, timeout,
                          os.path.join(log_dir, f'{run_name}.log'))

        if success:
            os.makedirs(run_dir, exist_ok=True)
            with open(os.path.join(run_dir, 'config.json'), 'w') as f:
                json.dump({
                    'config': cfg_id,
                    'name': run_name,
                    'seed': seed,
                    'note': cfg.get('note', ''),
                    'gps_sigma': cfg.get('gps_sigma', '') if cfg.get('use_gps', True) else '',
                    'use_gps': cfg.get('use_gps', True),
                    'use_leg_odom': cfg.get('use_leg_odom', True),
                    'degrade_odom': cfg.get('degrade_odom', False),
                    'duration': duration,
                    'launch_args': launch_args,
                }, f, indent=2)
            ok += 1
            print(f'   done in {time.time() - t0:.0f} s -> {run_dir}')
        else:
            failed += 1
            print(f'   FAILED after {time.time() - t0:.0f} s '
                  f'(see {os.path.join(log_dir, run_name + ".log")})')

    if not args.dry_run:
        print(f'\n{ok} ok, {failed} failed in {(time.time() - started) / 60:.1f} min')
        print(f'next: ros2 run go2_localization analyze_traj -- {output_dir} --aggregate')


if __name__ == '__main__':
    main()
