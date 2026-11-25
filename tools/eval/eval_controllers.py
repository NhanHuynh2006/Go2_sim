#!/usr/bin/env python3
"""Which control architecture walks smoothly past static and moving obstacles?

    python3 tools/eval/eval_controllers.py            # all controllers, all scenarios

Compared on a straight stretch of the real lab map (tools/tune_mppi.py's), with
the obstacles the robot met on 2026-09-16: blobs beside the path, a person
standing in it, and people crossing it at walking pace. The robot is not moved
by the command directly: a Go2 answers a velocity command with a lag (first
order, 0.25 s in speed, 0.15 s in turn rate), which is what turns a flickering
command into a stumble.

Controllers:
  tiered        regulated pure pursuit, MPPI whenever RPP's arc is blocked (as run on 16 Sep)
  tiered+       the same with 1 s mode hysteresis, output through cmd_smoother
  mppi+         MPPI only, following the path, output through cmd_smoother -- Nav2's design
Metrics: got past / hits (clearance under the body radius) / seconds / smallest
margin / wobble (std of turn rate) / stop-go (walking -> standing transitions)
/ flicker (mean |change| of the commanded speed per 0.1 s).
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'go2_navigation'))
from go2_navigation.cmd_smoother import Smoother                     # noqa: E402
from go2_navigation.local_planner import MPPI, LocalWindow, RegulatedPurePursuit, clear_goal   # noqa: E402
from go2_navigation.route_grid import ClearanceMap                   # noqa: E402
from tune_mppi import MAP, RADIUS, blob, straight_stretch             # noqa: E402

DT = 0.1
SPEED = 0.8


def person_crossing(path, at, speed, start_side, t_cross):
    """A person crossing the path at index `at`, reaching it at time t_cross."""
    tangent = path[min(at + 3, len(path) - 1)] - path[max(at - 3, 0)]
    heading = math.atan2(tangent[1], tangent[0])
    left = np.array([-math.sin(heading), math.cos(heading)])
    centre = path[at]

    def where(t):
        s = start_side * (t - t_cross) * speed
        body = centre - s * left
        ring = np.linspace(0, 2 * math.pi, 12, endpoint=False)
        return body + 0.25 * np.column_stack([np.cos(ring), np.sin(ring)])
    return where


def run(path, static, movers, kind, steps=600):
    window = LocalWindow(half_size=4.0, res=0.10)
    rpp = RegulatedPurePursuit(max_speed=SPEED, radius=RADIUS, dt=DT)
    mppi = MPPI(horizon=2.0, dt=DT, samples=400, max_speed=SPEED, radius=RADIUS, device='cpu')
    smooth = Smoother(max_vel=(1.0, 0.3, 0.8)) if kind != 'tiered' else None
    tangent = path[3] - path[0]
    pose = [path[0, 0], path[0, 1], math.atan2(tangent[1], tangent[0])]
    v_act = w_act = 0.0
    v_cmd = w_cmd = 0.0
    index, margin = 0, 9.9
    mode, mode_since, clear_n = 'tracking', 0.0, 0
    turns, speeds, cmds = [], [], []
    t = 0.0
    for k in range(steps):
        t = k * DT
        obs = [static] if len(static) else []
        obs += [m(t) for m in movers]
        obstacles = np.vstack(obs) if obs else np.empty((0, 2))
        near = path[max(0, index - 10):index + 90]
        window.build((pose[0], pose[1]), obstacles, near)
        remaining = (len(path) - 1 - index) * 0.15
        if kind in ('tiered', 'tiered+', 'tiered++'):
            v, w, target, arc = rpp.command(tuple(pose), v_cmd, near, min(index, 10), window, remaining)
            clear = rpp.arc_is_clear(arc, window)
            clear_n = clear_n + 1 if clear else 0
            if kind in ('tiered+', 'tiered++') and mode != 'tracking' and clear and (t - mode_since < 1.0 or clear_n < 5):
                clear = False
            if clear:
                if mode != 'tracking':
                    mode, mode_since = 'tracking', t
            else:
                if mode == 'tracking':
                    mode, mode_since = 'avoiding', t
                goal = near[min(target, len(near) - 1)]
                if kind == 'tiered++':
                    goal = clear_goal(near, min(index, 10), window)
                command, _, _ = mppi.step(tuple(pose), v_cmd, w_cmd, window, goal)
                v, w = command if command is not None else (0.0, 0.0)
                if kind in ('tiered+', 'tiered++'):
                    v = max(0.0, v)
        else:                                               # mppi only
            look = min(len(near) - 1, min(index, 10) + int(max(1.2, 2.0 * abs(v_cmd)) / 0.15))
            command, _, _ = mppi.step(tuple(pose), v_cmd, w_cmd, window, near[look])
            v, w = command if command is not None else (0.0, 0.0)
            v = max(0.0, v)
        if smooth is not None:
            smooth.command((v, 0.0, w), t)
            for j in range(5):                              # the smoother runs at 50 Hz
                out = smooth.step(DT / 5, t + j * DT / 5)
            v_cmd, w_cmd = out[0], out[2]
        else:
            v_cmd, w_cmd = v, w
        cmds.append(v_cmd)
        # the Go2's response lag
        v_act += (v_cmd - v_act) * (1 - math.exp(-DT / 0.25))
        w_act += (w_cmd - w_act) * (1 - math.exp(-DT / 0.15))
        pose[2] += w_act * DT
        pose[0] += v_act * math.cos(pose[2]) * DT
        pose[1] += v_act * math.sin(pose[2]) * DT
        turns.append(w_act)
        speeds.append(v_act)
        if len(obstacles):
            margin = min(margin, float(np.hypot(obstacles[:, 0] - pose[0], obstacles[:, 1] - pose[1]).min()))
        seg = path[index:index + 120]
        index += int(np.hypot(seg[:, 0] - pose[0], seg[:, 1] - pose[1]).argmin())
        if index >= len(path) - 3:
            break
    walking, stopgo = False, 0
    for s in speeds:
        if s > 0.2:
            walking = True
        elif s < 0.05 and walking:
            walking, stopgo = False, stopgo + 1
    return {'got': index >= len(path) - 3, 'hit': margin < RADIUS - 0.05, 'seconds': t,
            'margin': margin, 'wobble': float(np.std(turns)), 'stopgo': stopgo,
            'flicker': float(np.mean(np.abs(np.diff(cmds)))) if len(cmds) > 1 else 0.0}


def main():
    cmap = ClearanceMap(MAP)
    path = straight_stretch(cmap, length=16.0)
    at = min(len(path) - 25, 40)
    empty = np.empty((0, 2))
    scenarios = {
        'clear corridor': (empty, []),
        'blob left': (blob(path, at, 0.55, 0.18, 0), []),
        'blob right': (blob(path, at, -0.55, 0.18, 1), []),
        'person standing on the path': (blob(path, at, 0.0, 0.12, 2), []),
        'person crossing L->R 1 m/s': (empty, [person_crossing(path, at, 1.0, 1, 6.0)]),
        'person crossing R->L 1 m/s': (empty, [person_crossing(path, at, 1.0, -1, 7.0)]),
        'two people crossing': (empty, [person_crossing(path, at, 0.8, 1, 5.0),
                                        person_crossing(path, at + 12, 1.2, -1, 8.0)]),
    }
    print('%-30s %-8s | %4s %4s %6s %6s %6s %6s %7s' % ('scenario', 'control', 'got', 'hit', 'sec',
                                                       'margin', 'wobble', 'stopgo', 'flicker'))
    totals = {}
    for name, (static, movers) in scenarios.items():
        for kind in ('tiered', 'tiered+', 'tiered++', 'mppi+'):
            r = run(path, static, movers, kind)
            tot = totals.setdefault(kind, {'got': 0, 'hit': 0, 'seconds': 0, 'stopgo': 0, 'wobble': 0, 'flicker': 0})
            for key in tot:
                tot[key] += r[key]
            print('%-30s %-8s | %4s %4s %6.1f %6.2f %6.3f %6d %7.3f'
                  % (name, kind, 'yes' if r['got'] else 'NO', 'HIT' if r['hit'] else '-', r['seconds'],
                     r['margin'], r['wobble'], r['stopgo'], r['flicker']))
        print()
    n = len(scenarios)
    for kind, tot in totals.items():
        print('%-8s got %d/%d, hits %d, mean %.1f s, stop-go total %d, wobble %.3f, flicker %.3f'
              % (kind, tot['got'], n, tot['hit'], tot['seconds'] / n, tot['stopgo'], tot['wobble'] / n,
                 tot['flicker'] / n))


if __name__ == '__main__':
    main()
