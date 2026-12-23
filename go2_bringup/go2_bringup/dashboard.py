#!/usr/bin/env python3
"""Every number the Go2 reports, in one window beside the twin.

    ros2 run go2_bringup dashboard --ros-args -p robot_ip:=10.173.122.245

Runs on the operator's laptop. It subscribes only to small JSON status topics
that the robot already summarises -- never to a cloud or an image -- so opening
it cannot load the Wi-Fi it is helping to watch:

    /go2/status              bridge: battery, posture, feet, motors, gait
    /go2/tour/status         tour_driver: mode, progress, speeds, obstacles, people
    /go2/localization/status map_localizer: match quality
    /go2/camera/status       realsense_node: connection, rates, mount
    /go2/detector/status     yolo_detector: model, inference time
    /go2/system              system_monitor: CPU/GPU/RAM/temps/power, topic rates
    /scene_graph/json        scene_graph: objects found

Each panel greys out and says how old its data is when its source goes quiet,
so a dead node is obvious instead of showing a frozen last value.

It also pings the robot (round-trip time is the first thing to look at when the
gait stutters) and publishes a short head-up display of the key numbers as a
text marker above the robot on /go2/hud, for RViz.
"""

import json
import re
import subprocess
import threading
import time
import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

TOPICS = {
    'robot': '/go2/status',
    'tour': '/go2/tour/status',
    'loc': '/go2/localization/status',
    'camera': '/go2/camera/status',
    'detector': '/go2/detector/status',
    'system': '/go2/system',
    'ouster': '/go2/ouster/status',
    'scene': '/scene_graph/json',
}

# Topics whose silence stops the robot from driving safely.
CRITICAL = ['/go2/odom', '/go2/imu/data', '/go2/lidar/points', '/go2/localization/map_odom']

BG, PANEL, FG, DIM = '#14161a', '#1e2127', '#e6e6e6', '#6b7280'
GOOD, WARN, BAD, ACCENT = '#34d399', '#fbbf24', '#f87171', '#60a5fa'


class Feed(Node):
    """ROS side: keep the latest message and its arrival time per source."""

    def __init__(self):
        super().__init__('go2_dashboard')
        self.declare_parameter('robot_ip', '10.173.122.245')
        self.robot_ip = str(self.get_parameter('robot_ip').value)
        self.data = {k: None for k in TOPICS}
        self.stamp = {k: 0.0 for k in TOPICS}
        self.lock = threading.Lock()
        for key, topic in TOPICS.items():
            self.create_subscription(String, topic, self.store(key), 5)
        self.hud = self.create_publisher(MarkerArray, '/go2/hud', 1)
        self.rtt_ms = None
        threading.Thread(target=self.ping_loop, daemon=True).start()

    def store(self, key):
        def cb(msg):
            if key == 'loc':
                value = msg.data
            else:
                try:
                    value = json.loads(msg.data)
                except ValueError:
                    return
            with self.lock:
                self.data[key] = value
                self.stamp[key] = time.monotonic()
        return cb

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            return ({k: v for k, v in self.data.items()},
                    {k: (now - t if t else None) for k, t in self.stamp.items()})

    def ping_loop(self):
        while rclpy.ok():
            try:
                out = subprocess.run(['ping', '-c', '1', '-W', '1', self.robot_ip],
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                     universal_newlines=True, timeout=2.0).stdout
                m = re.search(r'time=([\d.]+)', out)
                self.rtt_ms = float(m.group(1)) if m else None
            except (OSError, subprocess.TimeoutExpired):
                self.rtt_ms = None
            time.sleep(2.0)

    def publish_hud(self, lines, colour):
        text = Marker()
        text.header.frame_id = 'base_link'
        text.header.stamp = self.get_clock().now().to_msg()
        text.ns, text.id = 'hud', 0
        text.type, text.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        text.pose.position.z = 0.95
        text.pose.orientation.w = 1.0
        text.scale.z = 0.12
        text.color.r, text.color.g, text.color.b = colour
        text.color.a = 1.0
        text.text = '\n'.join(lines)
        text.lifetime.sec = 2
        self.hud.publish(MarkerArray(markers=[text]))


def fmt(value, spec='%s', none='—'):
    if value is None:
        return none
    try:
        return spec % value
    except TypeError:
        return str(value)


def level_colour(value, good, warn, higher_is_better=True):
    if value is None:
        return DIM
    if higher_is_better:
        return GOOD if value >= good else (WARN if value >= warn else BAD)
    return GOOD if value <= good else (WARN if value <= warn else BAD)


class Panel:
    """A titled block of label/value rows with a staleness line."""

    def __init__(self, parent, title, row, col, rowspan=1):
        self.frame = tk.Frame(parent, bg=PANEL, padx=10, pady=8,
                              highlightthickness=1, highlightbackground='#2a2e36')
        self.frame.grid(row=row, column=col, rowspan=rowspan, sticky='nsew', padx=5, pady=5)
        head = tk.Frame(self.frame, bg=PANEL)
        head.pack(fill='x')
        tk.Label(head, text=title, bg=PANEL, fg=ACCENT,
                 font=('DejaVu Sans', 11, 'bold')).pack(side='left')
        self.age = tk.Label(head, text='', bg=PANEL, fg=DIM, font=('DejaVu Sans', 8))
        self.age.pack(side='right')
        self.body = tk.Frame(self.frame, bg=PANEL)
        self.body.pack(fill='both', expand=True, pady=(6, 0))
        self.rows = {}

    def row(self, key, label):
        line = tk.Frame(self.body, bg=PANEL)
        line.pack(fill='x', pady=1)
        tk.Label(line, text=label, bg=PANEL, fg=DIM, width=16, anchor='w',
                 font=('DejaVu Sans', 9)).pack(side='left')
        value = tk.Label(line, text='—', bg=PANEL, fg=FG, anchor='w',
                         font=('DejaVu Sans Mono', 10))
        value.pack(side='left', fill='x', expand=True)
        self.rows[key] = value
        return value

    def bar(self, key, label, width=150):
        line = tk.Frame(self.body, bg=PANEL)
        line.pack(fill='x', pady=1)
        tk.Label(line, text=label, bg=PANEL, fg=DIM, width=16, anchor='w',
                 font=('DejaVu Sans', 9)).pack(side='left')
        canvas = tk.Canvas(line, width=width, height=12, bg='#2a2e36', highlightthickness=0)
        canvas.pack(side='left')
        text = tk.Label(line, text='—', bg=PANEL, fg=FG, font=('DejaVu Sans Mono', 9))
        text.pack(side='left', padx=6)
        self.rows[key] = (canvas, text, width)

    def set(self, key, text, colour=FG):
        self.rows[key].config(text=text, fg=colour)

    def set_bar(self, key, fraction, text, colour):
        canvas, label, width = self.rows[key]
        canvas.delete('all')
        if fraction is not None:
            canvas.create_rectangle(0, 0, int(width * max(0.0, min(1.0, fraction))), 12,
                                    fill=colour, width=0)
        label.config(text=text, fg=colour if fraction is not None else DIM)

    def freshness(self, age, stale_after=3.0):
        if age is None:
            self.age.config(text='no data yet', fg=BAD)
            return False
        if age > stale_after:
            self.age.config(text='silent %.0f s' % age, fg=BAD)
            return False
        self.age.config(text='%.1f s ago' % age, fg=DIM)
        return True


class Dashboard:

    def __init__(self, feed):
        self.feed = feed
        self.root = tk.Tk()
        self.root.title('Go2 — digital twin telemetry')
        self.root.configure(bg=BG)
        self.root.geometry('1180x860')
        for c in range(3):
            self.root.grid_columnconfigure(c, weight=1, uniform='col')

        self.banner = tk.Label(self.root, text='waiting for the robot…', bg=BG, fg=WARN,
                               font=('DejaVu Sans', 15, 'bold'), anchor='w', padx=12)
        self.banner.grid(row=0, column=0, columnspan=3, sticky='ew', pady=(8, 2))

        self.robot = Panel(self.root, 'ROBOT', 1, 0)
        r = self.robot
        r.bar('battery', 'Battery')
        r.row('power', 'Voltage / current')
        r.row('posture', 'Body height')
        r.row('attitude', 'Roll / pitch / yaw')
        r.row('gait', 'Mode / gait')
        r.row('velocity', 'Measured velocity')
        r.row('gate', 'Drive gate')
        r.row('temp', 'Motor temp max')
        r.row('motors', 'Motor temps')
        for i, leg in enumerate(('FR', 'FL', 'RR', 'RL')):
            r.bar('foot%d' % i, 'Foot force %s' % leg, width=120)
        r.row('range', 'Go2 range F/B/L/R')

        self.nav = Panel(self.root, 'NAVIGATION', 1, 1)
        n = self.nav
        n.row('mode', 'Mode')
        n.bar('progress', 'Tour progress')
        n.row('distance', 'Travelled / elapsed')
        n.row('where', 'Map position')
        n.row('off', 'Off route')
        n.row('cmd', 'Command v / w')
        n.bar('score', 'Map match')
        n.row('pose', 'Pose trusted')
        n.row('perc', 'Perception age')
        n.row('n_lidar', 'Nearest: LiDAR')
        n.row('n_terrain', 'Nearest: terrain')
        n.row('n_camera', 'Nearest: camera')
        n.row('n_ouster', 'Nearest: Ouster')
        n.row('n_person', 'Nearest: person')
        n.row('people', 'People in view')
        n.row('mppi', 'MPPI')

        self.loc = Panel(self.root, 'LOCALISATION', 2, 1)
        self.loc_text = tk.Label(self.loc.body, text='—', bg=PANEL, fg=FG, justify='left',
                                 anchor='w', wraplength=360, font=('DejaVu Sans Mono', 9))
        self.loc_text.pack(fill='x')

        self.camera = Panel(self.root, 'CAMERA  ·  AI', 1, 2)
        c = self.camera
        c.row('link', 'RealSense')
        c.row('device', 'Device / firmware')
        c.row('rates', 'Colour / depth Hz')
        c.row('imu', 'Gyro / accel Hz')
        c.row('obst', 'Obstacle pts / Hz')
        c.row('fill', 'Depth fill')
        c.row('ctemp', 'Sensor temp')
        c.row('mount', 'Mount')
        c.row('os1', 'Ouster OS1')
        c.row('os1rate', 'OS1 frames / pts / IMU')
        c.row('model', 'Detector model')
        c.row('infer', 'Inference')
        c.row('scene', 'Scene objects')

        self.system = Panel(self.root, 'ROBOT COMPUTER  ·  LINK', 2, 0)
        s = self.system
        s.row('rtt', 'Wi-Fi round trip')
        s.row('wifi', 'Signal / bitrate')
        s.row('cpu', 'CPU per core')
        s.bar('gpu', 'GPU')
        s.bar('ram', 'RAM')
        s.row('temps', 'Temperatures')
        s.row('powerw', 'Board power')
        s.row('load', 'Load average')

        self.rates = Panel(self.root, 'TOPIC RATES (measured on the robot)', 2, 2)
        self.rate_labels = {}
        self.root.grid_rowconfigure(1, weight=3)
        self.root.grid_rowconfigure(2, weight=2)

    # -- refresh ------------------------------------------------------------
    def refresh(self):
        data, age = self.feed.snapshot()
        try:
            self.fill_robot(data['robot'], age['robot'])
            self.fill_nav(data['tour'], age['tour'])
            self.fill_loc(data['loc'], age['loc'])
            self.fill_camera(data['camera'], age['camera'], data['detector'],
                             age['detector'], data['scene'])
            self.fill_ouster(data['ouster'], age['ouster'])
            self.fill_system(data['system'], age['system'])
            self.fill_banner(data, age)
        except Exception as exc:                                   # noqa: BLE001
            self.banner.config(text='dashboard error: %s' % exc, fg=BAD)
        self.root.after(500, self.refresh)

    def fill_banner(self, data, age):
        robot, tour, system = data['robot'], data['tour'], data['system']
        problems = []
        if age['robot'] is None or age['robot'] > 3:
            problems.append('no bridge status')
        if robot and robot.get('blocked'):
            problems.append('drive gate: %s' % robot['blocked'])
        if system and age['system'] is not None and age['system'] < 3:
            critical = list(CRITICAL)
            if tour and tour.get('odom_topic') and tour['odom_topic'] not in critical:
                critical.append(tour['odom_topic'])       # e.g. /go2/odom/fused from the EKF
            dead = [t for t in critical if system.get('rates_hz', {}).get(t, 0) == 0]
            if dead:
                problems.append('silent: ' + ', '.join(dead))
        if tour and not tour.get('pose_trusted', True):
            problems.append('map pose not trusted')
        rtt = self.feed.rtt_ms
        if rtt is not None and rtt > 150:
            problems.append('Wi-Fi slow (%.0f ms)' % rtt)
        battery = robot.get('battery_pct') if robot else None
        if problems:
            self.banner.config(text='⚠  ' + '   ·   '.join(problems), fg=BAD)
        else:
            mode = tour.get('mode', 'idle') if tour else 'idle'
            self.banner.config(text='●  OK   ·   %s   ·   battery %s%%' % (mode, fmt(battery)),
                               fg=GOOD)
        lines = ['BAT %s%%  %s' % (fmt(battery), (tour or {}).get('mode', '-')),
                 'v %s m/s  match %s' % (fmt((tour or {}).get('cmd_v'), '%.2f'),
                                         fmt((tour or {}).get('match_score'), '%.2f'))]
        near = (tour or {}).get('nearest_m', {})
        if near:
            lines.append('nearest %.2f m' % min(near.values()))
        self.feed.publish_hud(lines, (0.2, 0.9, 0.5) if not problems else (1.0, 0.4, 0.35))

    def fill_robot(self, d, age):
        p = self.robot
        if not p.freshness(age) or d is None:
            return
        bat = d.get('battery_pct')
        p.set_bar('battery', (bat or 0) / 100.0, '%s %%' % fmt(bat),
                  level_colour(bat, 40, 20))
        p.set('power', '%s V   %s A' % (fmt(d.get('battery_v'), '%.1f'),
                                       fmt(d.get('power_a'), '%.1f')))
        h = d.get('body_height')
        p.set('posture', '%s m  %s' % (fmt(h, '%.3f'),
                                        '(lying)' if h is not None and h < 0.2 else ''),
              level_colour(h, 0.25, 0.2))
        p.set('attitude', '%s°  %s°  %s°' % (fmt(d.get('roll_deg'), '%+.1f'),
                                             fmt(d.get('pitch_deg'), '%+.1f'),
                                             fmt(d.get('yaw_deg'), '%+.1f')))
        p.set('gait', 'mode %s  gait %s' % (fmt(d.get('mode')), fmt(d.get('gait'))))
        vel = d.get('velocity') or [None, None]
        p.set('velocity', 'vx %s  vy %s  wz %s' % (fmt(vel[0], '%+.2f'), fmt(vel[1], '%+.2f'),
                                                   fmt(d.get('yaw_speed'), '%+.2f')))
        gate = d.get('blocked')
        p.set('gate', gate or ('driving' if d.get('driving') else 'clear'),
              BAD if gate else GOOD)
        t = d.get('motor_temp_max')
        p.set('temp', '%s °C' % fmt(t), level_colour(t, 60, 75, higher_is_better=False))
        temps = d.get('motor_temps')
        p.set('motors', ' '.join('%d' % v for v in temps) if temps else '—')
        feet = d.get('feet') or []
        contact = d.get('foot_contact') or []
        for i in range(4):
            if i < len(feet):
                on = contact[i] if i < len(contact) else feet[i] > 10
                p.set_bar('foot%d' % i, feet[i] / 60.0, '%d %s' % (feet[i], '●' if on else '○'),
                          GOOD if on else WARN)
        rng = d.get('range_obstacle')
        p.set('range', '  '.join('%.2f' % v for v in rng) if rng else '—')

    def fill_nav(self, d, age):
        p = self.nav
        if not p.freshness(age) or d is None:
            return
        mode = d.get('mode', '—') + ('  (detour)' if d.get('detour') else '')
        p.set('mode', mode, {'tracking': GOOD, 'avoiding': WARN}.get(d.get('mode'), BAD))
        pct = d.get('progress_pct')
        p.set_bar('progress', (pct or 0) / 100.0, '%s %%  (%s/%s)' % (
            fmt(pct, '%.1f'), fmt(d.get('point')), fmt(d.get('points'))), ACCENT)
        p.set('distance', '%s m   %s s' % (fmt(d.get('travelled_m'), '%.1f'),
                                          fmt(d.get('elapsed_s'), '%.0f')))
        p.set('where', '(%s, %s)' % (fmt(d.get('map_x'), '%.2f'), fmt(d.get('map_y'), '%.2f')))
        off = d.get('off_route_m')
        p.set('off', '%s m' % fmt(off, '%.2f'), level_colour(off, 0.3, 1.0, False))
        p.set('cmd', '%s m/s   %s rad/s  (max %s)' % (
            fmt(d.get('cmd_v'), '%.2f'), fmt(d.get('cmd_w'), '%+.2f'),
            fmt(d.get('max_speed'), '%.2f')))
        sc = d.get('match_score')
        p.set_bar('score', sc, fmt(sc, '%.2f'), level_colour(sc, 0.75, 0.6))
        trusted = d.get('pose_trusted')
        p.set('pose', 'yes' if trusted else 'NO — holding still', GOOD if trusted else BAD)
        pa = d.get('perception_age_s')
        p.set('perc', '%s s' % fmt(pa, '%.2f'), level_colour(pa, 0.5, 1.0, False))
        near = d.get('nearest_m', {})
        for src in ('lidar', 'terrain', 'camera', 'ouster', 'person'):
            v = near.get(src)
            p.set('n_' + src, '%s m' % fmt(v, '%.2f'), level_colour(v, 1.0, 0.6))
        people = d.get('people', [])
        p.set('people', ', '.join('%s %.0f%%' % (q['label'], 100 * q['score'])
                                  for q in people) or 'none')
        p.set('mppi', '%s × %s' % (fmt(d.get('mppi_samples')), fmt(d.get('mppi_backend'))))

    def fill_loc(self, text, age):
        if not self.loc.freshness(age, stale_after=12.0) or text is None:
            return
        colour = GOOD if text.startswith('tracking') or text.startswith('localised') else WARN
        self.loc_text.config(text=text, fg=colour)

    def fill_camera(self, d, age, det, det_age, scene):
        p = self.camera
        fresh = p.freshness(age)
        if fresh and d is not None:
            up = d.get('connected')
            p.set('link', 'connected' if up else 'NOT connected: %s' % d.get('error'),
                  GOOD if up else BAD)
            usb = d.get('usb')
            p.set('device', '%s  fw %s  USB %s' % (fmt(d.get('device')), fmt(d.get('firmware')),
                                                  fmt(usb)),
                  WARN if usb and str(usb).startswith('2') else FG)
            r = d.get('rates_hz', {})
            p.set('rates', '%s / %s' % (fmt(r.get('color')), fmt(r.get('depth'))))
            p.set('imu', '%s / %s' % (fmt(r.get('gyro')), fmt(r.get('accel'))))
            p.set('obst', '%s / %s' % (fmt(d.get('obstacle_points')), fmt(r.get('obstacles'))))
            fill = d.get('depth_fill')
            p.set('fill', '—' if fill is None else '%d%%' % (100 * fill),
                  level_colour(fill, 0.6, 0.3))
            p.set('ctemp', '%s °C' % fmt(d.get('temperature_c')))
            m = d.get('mount', {})
            pitch = m.get('pitch')
            p.set('mount', ('calibrated' if d.get('mount_calibrated') else 'NOT calibrated')
                  + '  z %s  pitch %s°' % (fmt(m.get('z'), '%.3f'),
                                           fmt(None if pitch is None else pitch * 57.2958,
                                               '%.1f')),
                  GOOD if d.get('mount_calibrated') else WARN)
        if det is not None and det_age is not None and det_age < 5:
            p.set('model', fmt(det.get('model')))
            ms = det.get('inference_ms')
            p.set('infer', '%s ms' % fmt(ms, '%.1f'), level_colour(ms, 40, 100, False))
        if scene is not None:
            objects = scene.get('objects', scene) if isinstance(scene, dict) else scene
            count = len(objects) if hasattr(objects, '__len__') else '—'
            p.set('scene', '%s' % count)

    def fill_ouster(self, d, age):
        p = self.camera
        if d is None or age is None or age > 3:
            p.set('os1', 'no status' if age is None else 'silent %.0f s' % age, BAD)
            return
        up = d.get('connected')
        p.set('os1', ('%s %s' % (fmt(d.get('model')), fmt(d.get('mode'))) if up
                      else 'NOT receiving: %s' % d.get('error')), GOOD if up else BAD)
        r = d.get('rates_hz', {})
        p.set('os1rate', '%s Hz / %s / %s Hz' % (fmt(r.get('frames')), fmt(d.get('points')),
                                                 fmt(r.get('imu'))),
              level_colour(r.get('frames'), 9, 5))

    def fill_system(self, d, age):
        p = self.system
        rtt = self.feed.rtt_ms
        p.set('rtt', '%s ms' % fmt(rtt, '%.0f', 'no reply'), level_colour(rtt, 60, 150, False))
        if not p.freshness(age) or d is None:
            return
        w = d.get('wifi', {})
        p.set('wifi', '%s dBm   %s Mbit/s   %s' % (fmt(w.get('signal_dbm')),
                                                  fmt(w.get('tx_mbit')), fmt(w.get('ssid'))),
              level_colour(w.get('signal_dbm'), -60, -72))
        cores = d.get('cpu_pct') or []
        p.set('cpu', ' '.join('%3s' % ('off' if c is None else '%d' % c) for c in cores))
        gpu = d.get('gpu_pct')
        p.set_bar('gpu', (gpu or 0) / 100.0, '%s %%' % fmt(gpu), ACCENT)
        ram = d.get('ram_mb')
        if ram:
            p.set_bar('ram', ram[0] / float(ram[1]), '%d / %d MB' % tuple(ram),
                      level_colour(ram[0] / float(ram[1]), 0.8, 0.92, False))
        # tegrastats names vary in case between JetPack releases (CPU vs cpu), and
        # absent sensors read -256 C; show the real ones that matter.
        temps = {k: v for k, v in d.get('temp_c', {}).items() if v > -50}
        hot = max(temps.values()) if temps else None
        p.set('temps', '  '.join('%s %.0f' % (k, v) for k, v in sorted(temps.items())
                                 if k.lower() in ('cpu', 'gpu', 'tj', 'soc0')) or '—',
              level_colour(hot, 70, 85, False))
        p.set('powerw', '%s W' % fmt(d.get('power_w'), '%.1f'))
        p.set('load', ' '.join('%.2f' % v for v in d.get('load', [])))

        rates = d.get('rates_hz', {})
        for topic in sorted(rates):
            if topic not in self.rate_labels:
                self.rate_labels[topic] = self.rates.row(topic, topic.replace('/go2/', ''))
            hz = rates[topic]
            colour = (BAD if hz == 0 and topic in CRITICAL else DIM if hz == 0 else GOOD)
            self.rates.set(topic, '%.1f Hz' % hz, colour)
        self.rates.freshness(age)

    def run(self):
        self.root.after(300, self.refresh)
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    feed = Feed()
    spinner = threading.Thread(target=rclpy.spin, args=(feed,), daemon=True)
    spinner.start()
    try:
        Dashboard(feed).run()
    finally:
        feed.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
