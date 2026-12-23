#!/usr/bin/env python3
"""How the robot's computer is doing, for the operator's dashboard.

    ros2 run go2_perception system_monitor        # on the Orin

Publishes ``/go2/system`` (std_msgs/String, JSON, 1 Hz): per-core CPU load,
GPU load, memory, temperatures and power from ``tegrastats``; Wi-Fi signal and
bitrate; and the measured rate of every topic the autonomy depends on.

The rates are measured *here*, on the robot, and only the numbers travel. A
dashboard on the laptop that subscribed to the LiDAR sweep to count it would
pull 128 kB messages across the very link whose saturation it is trying to
diagnose. The subscriptions are raw (serialized bytes, never deserialized), so
counting a 900 kB camera frame costs nothing but the count.
"""

import json
import re
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, Imu, PointCloud2
from std_msgs.msg import String

# topic -> (type, qos reliability)
WATCH = {
    '/go2/odom': Odometry,
    '/go2/odom/fused': Odometry,
    '/go2/imu/data': Imu,
    '/go2/lidar/points': PointCloud2,
    '/go2/terrain/obstacles': PointCloud2,
    '/go2/camera/color/image_raw': Image,
    '/go2/camera/aligned_depth/image_raw': Image,
    '/go2/camera/obstacles': PointCloud2,
    '/go2/camera/imu': Imu,
    '/go2/camera/detections/image/compressed': CompressedImage,
    '/go2/ouster/points': PointCloud2,
    '/go2/ouster/obstacles': PointCloud2,
    '/go2/ouster/imu': Imu,
    '/go2/localization/map_odom': Odometry,
    '/go2/cmd_vel': Twist,
}


def parse_tegrastats(line):
    out = {}
    m = re.search(r'RAM (\d+)/(\d+)MB', line)
    if m:
        out['ram_mb'] = [int(m.group(1)), int(m.group(2))]
    m = re.search(r'SWAP (\d+)/(\d+)MB', line)
    if m:
        out['swap_mb'] = [int(m.group(1)), int(m.group(2))]
    m = re.search(r'CPU \[([^\]]*)\]', line)
    if m:
        cores = []
        for core in m.group(1).split(','):
            c = re.match(r'(\d+)%', core.strip())
            cores.append(int(c.group(1)) if c else None)
        out['cpu_pct'] = cores
    m = re.search(r'GR3D_FREQ (\d+)%', line)
    if m:
        out['gpu_pct'] = int(m.group(1))
    temps = dict((name, float(val)) for name, val in
                 re.findall(r'(\w+)@(-?[\d.]+)C', line))
    if temps:
        out['temp_c'] = temps
    m = re.search(r'VDD_IN (\d+)mW', line)
    if m:
        out['power_w'] = round(int(m.group(1)) / 1000.0, 2)
    return out


class SystemMonitor(Node):

    def __init__(self):
        super().__init__('system_monitor')
        self.declare_parameter('wifi_interface', 'wlan0')
        self.wifi = str(self.get_parameter('wifi_interface').value)
        self.stamps = {t: [] for t in WATCH}
        self.lock = threading.Lock()
        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic, kind in WATCH.items():
            self.create_subscription(kind, topic, self.counter(topic), be, raw=True)
        self.pub = self.create_publisher(String, '/go2/system', 1)
        self.tegra = {}
        threading.Thread(target=self.read_tegrastats, daemon=True).start()
        self.create_timer(1.0, self.publish)

    def counter(self, topic):
        def cb(_):
            with self.lock:
                self.stamps[topic].append(time.monotonic())
        return cb

    def read_tegrastats(self):
        try:
            proc = subprocess.Popen(['tegrastats', '--interval', '1000'],
                                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                    universal_newlines=True)
        except OSError:
            self.tegra = {'error': 'tegrastats not available'}
            return
        for line in proc.stdout:
            self.tegra = parse_tegrastats(line)

    def wifi_link(self):
        try:
            text = subprocess.run(['iw', 'dev', self.wifi, 'link'], stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, universal_newlines=True,
                                  timeout=1.0).stdout
        except (OSError, subprocess.TimeoutExpired):
            return {}
        out = {}
        m = re.search(r'SSID: (.+)', text)
        if m:
            out['ssid'] = m.group(1).strip()
        m = re.search(r'signal: (-?\d+) dBm', text)
        if m:
            out['signal_dbm'] = int(m.group(1))
        m = re.search(r'tx bitrate: ([\d.]+)', text)
        if m:
            out['tx_mbit'] = float(m.group(1))
        return out

    def publish(self):
        now = time.monotonic()
        rates = {}
        with self.lock:
            for topic, stamps in self.stamps.items():
                while stamps and stamps[0] < now - 3.0:
                    stamps.pop(0)
                rates[topic] = round(len(stamps) / 3.0, 1)
        with open('/proc/loadavg') as fh:
            load = [float(v) for v in fh.read().split()[:3]]
        status = dict(self.tegra)
        status.update(rates_hz=rates, load=load, wifi=self.wifi_link(),
                      uptime_s=int(float(open('/proc/uptime').read().split()[0])))
        self.pub.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args)
    node = SystemMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
