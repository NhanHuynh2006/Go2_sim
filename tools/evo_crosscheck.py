#!/usr/bin/env python3
"""Check our trajectory metrics against `evo`, the standard tool.

    pip install --user evo
    ./tools/evo_crosscheck.py ~/go2_experiments/B_seed0

Every number in docs/EXPERIMENTS.md comes from `go2_localization/traj_metrics`,
about a hundred lines of numpy. That is worth trusting only if it agrees with an
implementation nobody here wrote. `traj_logger` already writes TUM files beside
the CSV, so evo can read the same run without conversion.

Both are reported raw *and* Umeyama-aligned, because that flag is the usual
reason two ATE numbers for the same trajectory disagree: `evo_ape -a` fits a
rigid transform first and reports what is left, which is the right thing for an
estimate with no absolute reference and the wrong thing for one anchored to the
world (see analyze_traj's DEFAULT_ALIGN).

Measured on A_seed0 (no GPS, 180 s):

    ekf      ours 0.163 m   evo raw 0.162174 m   evo aligned 0.056955 m
    legodom  ours 0.152 m   evo raw 0.150705 m   evo aligned 0.054975 m

1 mm apart, which is sampling noise between the two readers.
"""

import argparse
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'go2_localization'))


def evo_ape(gt, est, aligned):
    cmd = ['evo_ape', 'tum', gt, est, '--no_warnings'] + (['-a'] if aligned else [])
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=300).stdout
    except FileNotFoundError:
        raise SystemExit('evo is not installed:  pip install --user evo')
    m = re.search(r'rmse\s+([0-9.]+)', out)
    return float(m.group(1)) if m else None


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--sources', nargs='*', default=['ekf', 'legodom', 'gps', 'lidar'])
    args = ap.parse_args()

    run = os.path.expanduser(args.run_dir)
    gt = os.path.join(run, 'gt.tum')
    if not os.path.exists(gt):
        raise SystemExit(f'no ground truth TUM file in {run}')

    from go2_localization import traj_metrics as tm
    cols = tm.load_csv(os.path.join(run, 'traj.csv'))

    print(f'{"source":10s} {"ours":>10s} {"evo raw":>10s} {"evo aligned":>12s}  {"diff":>8s}')
    for name in args.sources:
        est = os.path.join(run, f'{name}.tum')
        if not os.path.exists(est):
            continue
        res = tm.evaluate(cols, name, align=False)
        ours = res.get('ate', {}).get('rmse') if 'ate' in res else None
        raw = evo_ape(gt, est, aligned=False)
        ali = evo_ape(gt, est, aligned=True)
        diff = ('' if ours is None or raw is None else f'{abs(ours - raw) * 1000:.1f} mm')
        print(f'{name:10s} {ours if ours is not None else float("nan"):10.4f} '
              f'{raw if raw is not None else float("nan"):10.4f} '
              f'{ali if ali is not None else float("nan"):12.4f}  {diff:>8s}')


if __name__ == '__main__':
    main()
