#!/usr/bin/env python3
"""Cut a mapping bag down to what SLAM needs before it crosses the Wi-Fi.

Runs on the robot (Python 3.8, ROS 2 Foxy sourced for rclpy only):

    source /opt/ros/foxy/setup.bash
    python3 slim_bag.py ~/maps/scan_20260911_121233 ~/maps/scan_20260911_121233_slim

Why: the robot records ~7 MB/s when /utlidar/cloud_deskewed is included (96 %
of it is zero padding) and the Wi-Fi to the laptop was measured at ~1.5 MB/s,
so a ten-minute walk took the better part of an hour to copy. SLAM needs the
raw cloud and the IMU - ~1.7 MB/s - and only the part where the robot moves.

* keeps only --topics (default: /utlidar/cloud, /utlidar/imu, /utlidar/robot_odom);
* trims the still start and end, using /utlidar/robot_odom: everything from
  --pad seconds before the body first moves --move metres, to --pad seconds after
  it last does. FAST-LIO wants a few still seconds to initialise, hence the pad.

Output is a plain sqlite3 bag in the same format (metadata version 4), which
ROS 2 Lyrical reads directly.
"""

import argparse
import math
import os
import sqlite3
import sys

DEFAULT_TOPICS = ['/utlidar/cloud', '/utlidar/imu', '/utlidar/robot_odom']


def db_path(bag_dir):
    files = [f for f in os.listdir(bag_dir) if f.endswith('.db3')]
    if len(files) != 1:
        sys.exit(f'{bag_dir}: expected one .db3, found {files}')
    return os.path.join(bag_dir, files[0])


def motion_window(con, odom_id, move, pad):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    first = None
    t_start = t_end = None
    for t, data in con.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp', (odom_id,)):
        p = deserialize_message(data, Odometry).pose.pose.position
        if first is None:
            first = (p.x, p.y)
            last_pos = first
            continue
        if math.hypot(p.x - last_pos[0], p.y - last_pos[1]) > move:
            if t_start is None:
                t_start = t
            t_end = t
            last_pos = (p.x, p.y)
    if t_start is None:
        return None
    return t_start - int(pad * 1e9), t_end + int(pad * 1e9)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--topics', nargs='+', default=DEFAULT_TOPICS)
    ap.add_argument('--move', type=float, default=0.05,
                    help='metres of body motion that count as moving')
    ap.add_argument('--pad', type=float, default=5.0,
                    help='still seconds kept before the first and after the last motion')
    ap.add_argument('--no-trim', action='store_true', help='keep the whole time range')
    ap.add_argument('--max-seconds', type=float, default=0.0,
                    help='keep at most this much from the start of the window (0 = all)')
    args = ap.parse_args()

    src = sqlite3.connect(db_path(args.bag))
    topics = {name: row for row in src.execute('SELECT * FROM topics') for name in [row[1]]}
    missing = [t for t in args.topics if t not in topics]
    if missing:
        sys.exit(f'not in the bag: {missing}; it has {sorted(topics)}')
    ids = [topics[t][0] for t in args.topics]

    lo, hi = -1, 2 ** 63 - 1
    if not args.no_trim:
        if '/utlidar/robot_odom' not in topics:
            sys.exit('trimming needs /utlidar/robot_odom in the bag (or pass --no-trim)')
        window = motion_window(src, topics['/utlidar/robot_odom'][0], args.move, args.pad)
        if window is None:
            sys.exit(f'the robot never moved more than {args.move} m - nothing to map')
        lo, hi = window
    if args.max_seconds > 0:
        if lo < 0:
            lo = src.execute('SELECT MIN(timestamp) FROM messages').fetchone()[0]
        hi = min(hi, lo + int(args.max_seconds * 1e9))

    os.makedirs(args.out, exist_ok=False)
    name = os.path.basename(os.path.normpath(args.out))
    dst = sqlite3.connect(os.path.join(args.out, name + '_0.db3'))
    for (sql,) in src.execute("SELECT sql FROM sqlite_master WHERE sql IS NOT NULL"):
        dst.execute(sql)
    for t in args.topics:
        dst.execute('INSERT INTO topics VALUES (?,?,?,?,?)', topics[t])
    marks = ','.join('?' * len(ids))
    rows = src.execute(
        f'SELECT id, topic_id, timestamp, data FROM messages '
        f'WHERE topic_id IN ({marks}) AND timestamp BETWEEN ? AND ? ORDER BY timestamp',
        ids + [lo, hi])
    dst.executemany('INSERT INTO messages VALUES (?,?,?,?)', rows)
    dst.commit()

    counts = dict(dst.execute('SELECT topic_id, COUNT(*) FROM messages GROUP BY topic_id'))
    t0, t1 = dst.execute('SELECT MIN(timestamp), MAX(timestamp) FROM messages').fetchone()
    dst.close()

    lines = ['rosbag2_bagfile_information:', '  version: 4', '  storage_identifier: sqlite3',
             '  relative_file_paths:', f'    - {name}_0.db3',
             '  duration:', f'    nanoseconds: {t1 - t0}',
             '  starting_time:', f'    nanoseconds_since_epoch: {t0}',
             f'  message_count: {sum(counts.values())}', '  topics_with_message_count:']
    for t in args.topics:
        tid, tname, ttype, fmt, _ = topics[t]
        lines += ['    - topic_metadata:', f'        name: {tname}', f'        type: {ttype}',
                  f'        serialization_format: {fmt}', '        offered_qos_profiles: ""',
                  f'      message_count: {counts.get(tid, 0)}']
    lines += ['  compression_format: ""', '  compression_mode: ""']
    with open(os.path.join(args.out, 'metadata.yaml'), 'w') as f:
        f.write('\n'.join(lines) + '\n')

    size = os.path.getsize(os.path.join(args.out, name + '_0.db3')) / 1e6
    print(f'{(t1 - t0) / 1e9:.1f} s kept, {sum(counts.values())} messages, {size:.0f} MB -> {args.out}')
    for t in args.topics:
        print(f'  {t}: {counts.get(topics[t][0], 0)}')


if __name__ == '__main__':
    main()
