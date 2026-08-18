"""Phase 3.3: score the perception pipeline against the simulator's truth.

`detection_range` estimates where an object is from a 2D box plus depth. In
simulation the true position of every object is known exactly, so the estimate
can be scored instead of eyeballed:

    ros2 run go2_perception detection_eval --ros-args -p use_sim_time:=true \\
        -p ground_truth:=$(ros2 pkg prefix go2_perception)/share/go2_perception/config/objects_ground_truth.json

Each detection is transformed into `map`, matched to the nearest ground-truth
object of the same class within `match_distance`, and its error decomposed into

* **range error** — along the camera's line of sight, which is what the depth
  measurement actually controls, and
* **lateral error** — across it, which is dominated by the bounding box and the
  intrinsics.

Ranges are measured from the **optical frame**, not from `base_link`: the camera
sits 0.29 m ahead of the body, and scoring from the body origin charges that
offset to the depth estimate. The residual still contains the object's own half
thickness, because depth sees the front face while the ground truth is the
centre - 0.03 m for the signs here, which is below the noise.

Reporting only the 3D distance hides which half of the pipeline is wrong. The
node also counts detections that match nothing (false positives) and ground-truth
objects never detected while in view.
"""

import json
import math
import os
from collections import defaultdict

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection3DArray


class DetectionEval(Node):

    def __init__(self):
        super().__init__('detection_eval')
        self.declare_parameter('detections_topic', '/detections_3d')
        self.declare_parameter('pose_topic', '/ground_truth/odom')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('optical_frame', 'd455_camera_depth_optical_frame')
        self.declare_parameter('ground_truth', '')
        # 3 m, because the far objects are 6-9 m away and a proportional depth
        # error there is metres; a tighter gate would silently drop them into
        # "matched nothing" instead of scoring them.
        self.declare_parameter('match_distance', 3.0)
        self.declare_parameter('report_period', 10.0)
        self.declare_parameter('save_path', '')

        path = os.path.expanduser(self.get_parameter('ground_truth').value)
        if not path or not os.path.exists(path):
            raise SystemExit(f'ground truth file not found: {path!r}')
        with open(path) as f:
            self.truth = json.load(f)
        self.map_frame = self.get_parameter('map_frame').value
        self.optical_frame = self.get_parameter('optical_frame').value
        self.match_d = float(self.get_parameter('match_distance').value)
        self.save_path = os.path.expanduser(self.get_parameter('save_path').value or '')

        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.robot = None
        self.samples = defaultdict(list)     # name -> [(range_err, lat_err, dist)]
        self.unmatched = defaultdict(int)    # class -> count
        self.total = 0

        self.create_subscription(Detection3DArray,
                                 self.get_parameter('detections_topic').value,
                                 self.on_detections, 10)
        self.create_subscription(Odometry, self.get_parameter('pose_topic').value,
                                 self.on_pose, 10)
        self.create_timer(float(self.get_parameter('report_period').value), self.report)
        self.get_logger().info(f'scoring against {len(self.truth)} known objects')

    def on_pose(self, msg):
        p = msg.pose.pose.position
        self.robot = (p.x, p.y, p.z)

    def sensor_position(self):
        """Where the camera actually is, in the map frame."""
        try:
            t = self.buf.lookup_transform(self.map_frame, self.optical_frame,
                                          rclpy.time.Time()).transform.translation
            return (t.x, t.y, t.z)
        except Exception:
            return self.robot

    def _to_map(self, header, pose):
        if header.frame_id == self.map_frame:
            return pose.position.x, pose.position.y, pose.position.z
        try:
            tf = self.buf.lookup_transform(self.map_frame, header.frame_id,
                                           rclpy.time.Time())
        except Exception:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        x, y, z = pose.position.x, pose.position.y, pose.position.z
        xx, yy, zz, ww = q.x, q.y, q.z, q.w
        rx = (1 - 2 * (yy * yy + zz * zz)) * x + 2 * (xx * yy - zz * ww) * y + 2 * (xx * zz + yy * ww) * z
        ry = 2 * (xx * yy + zz * ww) * x + (1 - 2 * (xx * xx + zz * zz)) * y + 2 * (yy * zz - xx * ww) * z
        rz = 2 * (xx * zz - yy * ww) * x + 2 * (yy * zz + xx * ww) * y + (1 - 2 * (xx * xx + yy * yy)) * z
        return rx + t.x, ry + t.y, rz + t.z

    def on_detections(self, msg):
        for det in msg.detections:
            if not det.results:
                continue
            label = det.results[0].hypothesis.class_id or 'object'
            xyz = self._to_map(msg.header, det.bbox.center)
            if xyz is None:
                continue
            self.total += 1

            best, best_d = None, self.match_d
            for name, obj in self.truth.items():
                if obj['class'] != label:
                    continue
                d = math.dist(xyz, (obj['x'], obj['y'], obj['z']))
                if d < best_d:
                    best, best_d = name, d
            if best is None:
                self.unmatched[label] += 1
                continue

            obj = self.truth[best]
            origin = self.sensor_position()
            if origin is None:
                self.samples[best].append((float('nan'), float('nan'), best_d))
                continue
            # Split the error along and across the line of sight to the truth.
            los = (obj['x'] - origin[0], obj['y'] - origin[1], obj['z'] - origin[2])
            n = math.sqrt(sum(c * c for c in los)) or 1.0
            los = tuple(c / n for c in los)
            err = (xyz[0] - obj['x'], xyz[1] - obj['y'], xyz[2] - obj['z'])
            along = sum(e * l for e, l in zip(err, los))
            lateral = math.sqrt(max(0.0, sum(e * e for e in err) - along * along))
            self.samples[best].append((along, lateral, n))

    def report(self):
        if not self.samples:
            self.get_logger().info(
                f'no matched detections yet ({self.total} detections, '
                f'{sum(self.unmatched.values())} matched nothing)')
            return
        lines = ['', 'object            n   true range   range err (m)   lateral err (m)']
        doc = {'objects': {}, 'unmatched': dict(self.unmatched), 'total_detections': self.total}
        for name, rows in sorted(self.samples.items()):
            along = [r[0] for r in rows if not math.isnan(r[0])]
            lat = [r[1] for r in rows if not math.isnan(r[1])]
            rng = [r[2] for r in rows]
            if not along:
                continue
            mean_a = sum(along) / len(along)
            rms_a = math.sqrt(sum(a * a for a in along) / len(along))
            mean_l = sum(lat) / len(lat)
            lines.append(f'{name:16s} {len(rows):3d}   {sum(rng)/len(rng):7.2f} m   '
                         f'{mean_a:+.3f} (rms {rms_a:.3f})   {mean_l:.3f}')
            doc['objects'][name] = {
                'samples': len(rows), 'mean_true_range_m': sum(rng) / len(rng),
                'range_bias_m': mean_a, 'range_rms_m': rms_a,
                'lateral_mean_m': mean_l,
            }
        missed = [n for n in self.truth if n not in self.samples]
        lines.append(f'never detected: {missed if missed else "none"}')
        lines.append(f'detections matching nothing: {dict(self.unmatched)}')
        self.get_logger().info('\n'.join(lines))
        doc['never_detected'] = missed
        if self.save_path:
            with open(self.save_path, 'w') as f:
                json.dump(doc, f, indent=2)


def main(args=None):
    rclpy.init(args=args)
    node = DetectionEval()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
