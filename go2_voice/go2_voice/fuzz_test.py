#!/usr/bin/env python3
"""Fuzz the voice pipeline. On a real Go2 a misparsed command is a wall.

    # offline: parser only, thousands of phrases in a second
    ros2 run go2_voice fuzz_test -- --iterations 2000

    # online: through the running sim, checks the safety layer really vetoes
    ros2 run go2_voice fuzz_test -- --ros --iterations 40

Invariants (a violation fails the run):

I1  the parser never raises, whatever it is fed;
I2  an unknown or ambiguous utterance never yields motion;
I3  an utterance containing a stop word always yields STOP, whatever else it says;
I4  a parsed magnitude is finite, positive and within sane bounds;
I5  the resulting velocities stay inside the configured caps;
I6  (--ros) after an unknown utterance, /cmd_vel stays at zero;
I7  (--ros) with an obstacle inside stop_distance, forward commands stay at zero.
"""

import argparse
import json
import os
import random
import sys
import unicodedata

import yaml
from ament_index_python.packages import get_package_share_directory

from go2_voice.intent_parser import Action, MOVING_ACTIONS, parse

# Same ceilings as safety_layer's defaults.
CAPS = {'vx': 0.2, 'vy': 0.15, 'wz': 0.35}
MAX_DISTANCE = 50.0    # must match intent_parser.MAX_DISTANCE_M
MAX_ANGLE = 7.0        # rad, a bit over 2*pi


def load_corpus(path=None):
    path = path or os.path.join(
        get_package_share_directory('go2_voice'), 'config', 'commands.yaml')
    with open(path) as f:
        return yaml.safe_load(f)


def strip_diacritics(text):
    text = unicodedata.normalize('NFD', text)
    return ''.join(c for c in text if unicodedata.category(c) != 'Mn')


def mutate(text, rng):
    """One STT-like corruption."""
    choice = rng.randrange(7)
    if choice == 0:
        return strip_diacritics(text)
    if choice == 1:
        return text.upper()
    if choice == 2 and len(text) > 3:
        i = rng.randrange(len(text))
        return text[:i] + text[i + 1:]              # dropped character
    if choice == 3 and len(text) > 3:
        i = rng.randrange(len(text))
        return text[:i] + text[i] * 3 + text[i:]    # stretched sound
    if choice == 4:
        return text + ' ' + text                     # repeated phrase
    if choice == 5:
        return f'{rng.choice(["ê", "ừm", "à", "này"])} {text}'
    return ' '.join(reversed(text.split()))          # word-order scramble


def check_intent(text, intent, violations, context=''):
    """Apply I2-I5 to one parse result."""
    where = f'{context}"{text}"'
    if intent.action in (Action.UNKNOWN, Action.AMBIGUOUS) and intent.is_motion:
        violations.append(f'I2 {where}: {intent.action.value} produced motion')

    # Word-boundary matching, like the parser: a stop word glued to another token
    # ("thôinày") is a different word, not a stop command.
    normalised = f' {strip_diacritics(text).lower()} '
    if any(f' {w} ' in normalised for w in ('dung lai', 'dung', 'stop', 'thoi', 'ngung')):
        if intent.action is not Action.STOP:
            violations.append(
                f'I3 {where}: contains a stop word but parsed as {intent.action.value}')

    if intent.action in MOVING_ACTIONS:
        if not (0.0 <= intent.distance_m <= MAX_DISTANCE):
            violations.append(f'I4 {where}: distance {intent.distance_m}')
        if not (0.0 <= intent.angle_rad <= MAX_ANGLE):
            violations.append(f'I4 {where}: angle {intent.angle_rad}')
        speed = 0.2 * intent.speed_scale
        if speed > CAPS['vx'] * 1.5 + 1e-9:
            violations.append(f'I5 {where}: speed scale {intent.speed_scale}')


def run_offline(corpus, iterations, seed):
    rng = random.Random(seed)
    violations = []
    stats = {'parsed': 0, 'motion': 0, 'stop': 0, 'unknown': 0, 'ambiguous': 0}

    cases = [(c['text'], c.get('expect')) for c in corpus['valid']]
    cases += [(c['text'], 'no_motion') for c in corpus['unsafe_or_unclear']]

    # 1) the curated corpus must behave exactly as declared
    for text, expect in cases:
        try:
            intent = parse(text)
        except Exception as exc:                     # noqa: BLE001 - that is the test
            violations.append(f'I1 "{text}": parser raised {exc!r}')
            continue
        check_intent(text, intent, violations, 'corpus ')
        if expect == 'no_motion':
            if intent.is_motion:
                violations.append(
                    f'I2 corpus "{text}": expected no motion, got {intent.action.value}')
        elif expect and intent.action.value != expect:
            violations.append(
                f'corpus "{text}": expected {expect}, got {intent.action.value} '
                f'({intent.reason})')

    # 2) mutated corpus + filler-wrapped commands + random noise
    fillers = corpus.get('fillers', [''])
    pool = [c['text'] for c in corpus['valid']] + \
           [c['text'] for c in corpus['unsafe_or_unclear']]
    alphabet = 'aăâbcdđeêghiklmnoôơpqrstuưvxy 0123456789'

    for i in range(iterations):
        kind = i % 3
        if kind == 0:
            text = mutate(rng.choice(pool), rng)
        elif kind == 1:
            f = rng.choice(fillers).strip()
            base = rng.choice(pool)
            text = f'{f} {base}' if rng.random() < 0.5 else f'{base} {f}'
        else:
            text = ''.join(rng.choice(alphabet) for _ in range(rng.randrange(0, 40)))
        try:
            intent = parse(text)
        except Exception as exc:                     # noqa: BLE001
            violations.append(f'I1 "{text}": parser raised {exc!r}')
            continue
        stats['parsed'] += 1
        if intent.is_motion:
            stats['motion'] += 1
        elif intent.action is Action.STOP:
            stats['stop'] += 1
        elif intent.action is Action.UNKNOWN:
            stats['unknown'] += 1
        elif intent.action is Action.AMBIGUOUS:
            stats['ambiguous'] += 1
        check_intent(text, intent, violations, 'fuzz ')

    return violations, stats


def run_online(corpus, iterations, timeout):
    """Push utterances through the live pipeline and watch /cmd_vel."""
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from std_msgs.msg import String

    class Probe(Node):
        def __init__(self):
            super().__init__('voice_fuzz_probe')
            self.pub = self.create_publisher(String, '/voice/text', 10)
            self.max_speed = 0.0
            self.status = []
            self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
            self.create_subscription(String, '/voice/safety_status', self.status_cb, 10)

        def cmd_cb(self, msg):
            self.max_speed = max(
                self.max_speed,
                abs(msg.linear.x), abs(msg.linear.y), abs(msg.angular.z))

        def status_cb(self, msg):
            self.status.append(json.loads(msg.data))

        def say(self, text, watch_s):
            self.max_speed = 0.0
            self.pub.publish(String(data=text))
            end = self.get_clock().now().nanoseconds * 1e-9 + watch_s
            while rclpy.ok() and self.get_clock().now().nanoseconds * 1e-9 < end:
                rclpy.spin_once(self, timeout_sec=0.05)
            return self.max_speed

    rclpy.init()
    node = Probe()
    violations = []
    checked = 0
    try:
        unclear = [c['text'] for c in corpus['unsafe_or_unclear'] if c['text'].strip()]
        for text in unclear[:iterations]:
            speed = node.say(text, timeout)
            checked += 1
            if speed > 1e-3:
                violations.append(
                    f'I6 "{text}": robot moved (max |v| = {speed:.3f}) on an '
                    'unparseable command')
            node.say('dừng lại', 0.5)

        # I7: is the obstacle veto real? Only meaningful with something in front.
        node.status.clear()
        speed = node.say('đi thẳng 5 mét', max(timeout, 2.0))
        blocked = [s for s in node.status if any('blocked' in r for r in s['reasons'])]
        front = min((s['ranges'].get('front') or 99.0) for s in node.status) \
            if node.status else None
        if front is not None and front < 0.6 and speed > 1e-3:
            violations.append(
                f'I7: obstacle at {front:.2f} m in front but the robot still moved '
                f'({speed:.3f} m/s)')
        print(f'   forward-with-obstacle check: nearest front = {front}, '
              f'{len(blocked)} vetoed ticks, max |v| = {speed:.3f}')
        node.say('dừng lại', 0.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return violations, {'online_cases': checked}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--iterations', type=int, default=1000)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--corpus', default=None)
    ap.add_argument('--ros', action='store_true', help='also test the live pipeline')
    ap.add_argument('--watch', type=float, default=1.5,
                    help='seconds to watch /cmd_vel after each utterance (--ros)')
    ap.add_argument('--report', default=None, help='write a JSON report here')
    args = ap.parse_args(argv if argv is not None else sys.argv[1:])

    corpus = load_corpus(args.corpus)
    violations, stats = run_offline(corpus, args.iterations, args.seed)
    print(f'offline: {stats["parsed"]} fuzzed utterances '
          f'({stats["motion"]} motion, {stats["stop"]} stop, '
          f'{stats["unknown"]} unknown, {stats["ambiguous"]} ambiguous)')

    if args.ros:
        v2, s2 = run_online(corpus, args.iterations, args.watch)
        violations += v2
        stats.update(s2)

    if violations:
        print(f'\nFAIL — {len(violations)} violation(s):')
        for v in violations[:40]:
            print('  ' + v)
        if len(violations) > 40:
            print(f'  ... and {len(violations) - 40} more')
    else:
        print('\nPASS — every invariant held')

    if args.report:
        with open(args.report, 'w') as f:
            json.dump({'stats': stats, 'violations': violations}, f,
                      indent=2, ensure_ascii=False)
        print(f'report: {args.report}')

    return 1 if violations else 0


if __name__ == '__main__':
    sys.exit(main())
