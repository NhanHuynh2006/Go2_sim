"""Phase 7: a running scene graph built from 3D detections.

`detection_range` turns each camera frame into `Detection3DArray` — a list that
forgets everything the moment the next frame arrives. A scene graph is the
persistent version: objects with an identity, a position in `map`, a class, how
often they have been seen, and their spatial relations to each other.

    ros2 run go2_perception scene_graph --ros-args -p use_sim_time:=true
    ros2 topic echo /scene_graph/json --once        # the graph, as JSON
    # /scene_graph/markers renders it in RViz

Design decisions worth stating, because they are where this kind of node usually
goes wrong:

* **Association is nearest-neighbour in `map`, gated by class and distance.**
  Anything cleverer (appearance embeddings, Hungarian assignment) needs data this
  simulator cannot yet provide, and a gate of a metre is honest about the depth
  error at range.
* **Objects must be confirmed.** A detection seen once is a hypothesis; the graph
  only exports objects seen `min_observations` times, so a single YOLO false
  positive does not become furniture.
* **Positions are a running mean**, which is the right estimator when the error
  is dominated by independent per-frame depth noise, and cheap enough to run at
  camera rate.
* **Relations are recomputed, never accumulated**: `near` (within
  `relation_distance`), and `left_of` / `right_of` / `above` from the robot's
  current viewpoint, so the graph answers "what is next to what" without
  pretending to know more.
"""

import json
import math
import os

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection3DArray
from visualization_msgs.msg import Marker, MarkerArray


class TrackedObject:

    __slots__ = ('oid', 'label', 'x', 'y', 'z', 'n', 'score', 'first_seen', 'last_seen')

    def __init__(self, oid, label, x, y, z, score, stamp):
        self.oid = oid
        self.label = label
        self.x, self.y, self.z = x, y, z
        self.n = 1
        self.score = score
        self.first_seen = stamp
        self.last_seen = stamp

    def update(self, x, y, z, score, stamp):
        # Running mean: each new observation is an independent noisy sample.
        self.n += 1
        w = 1.0 / self.n
        self.x += (x - self.x) * w
        self.y += (y - self.y) * w
        self.z += (z - self.z) * w
        self.score = max(self.score, score)
        self.last_seen = stamp

    def as_dict(self):
        return {
            'id': self.oid, 'label': self.label,
            'position': {'x': round(self.x, 3), 'y': round(self.y, 3),
                         'z': round(self.z, 3)},
            'observations': self.n, 'score': round(self.score, 3),
            'first_seen': round(self.first_seen, 2),
            'last_seen': round(self.last_seen, 2),
        }


class SceneGraph(Node):

    def __init__(self):
        super().__init__('scene_graph')
        self.declare_parameter('detections_topic', '/detections_3d')
        self.declare_parameter('pose_topic', '/odometry/global')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('association_distance', 1.0)   # m
        self.declare_parameter('relation_distance', 2.5)      # m
        self.declare_parameter('min_observations', 3)
        # 0.5, because at 0.2-0.35 YOLOv8n hallucinates on this low-fidelity
        # render: a tour of five objects also produced "airplane", "bird" and
        # "person" detections, and three sightings of one of those is enough to
        # become a permanent object in the graph.
        self.declare_parameter('min_score', 0.5)
        self.declare_parameter('publish_period', 1.0)
        # People walk: every few metres of theirs is a new object, and a real
        # walk left ~100 "person" nodes in the graph. Relations are O(n^2), so
        # the marker array grew until RViz was killed by the OOM killer twice
        # (2026-09-16). Moving classes are forgotten quickly, the graph is
        # capped at the most recently seen objects, and so is the edge list.
        self.declare_parameter('transient_classes', ['person', 'cat', 'dog', 'bird'])
        self.declare_parameter('transient_seconds', 20.0)
        self.declare_parameter('forget_after', 900.0)     # s unseen, any object
        self.declare_parameter('max_objects', 60)
        self.declare_parameter('max_relations', 150)
        self.declare_parameter('save_path', '')

        self.map_frame = self.get_parameter('map_frame').value
        self.assoc = float(self.get_parameter('association_distance').value)
        self.rel_d = float(self.get_parameter('relation_distance').value)
        self.min_obs = int(self.get_parameter('min_observations').value)
        self.min_score = float(self.get_parameter('min_score').value)
        self.save_path = os.path.expanduser(self.get_parameter('save_path').value or '')
        self.transient = set(str(c) for c in self.get_parameter('transient_classes').value)
        self.transient_s = float(self.get_parameter('transient_seconds').value)
        self.forget_after = float(self.get_parameter('forget_after').value)
        self.max_objects = int(self.get_parameter('max_objects').value)
        self.max_relations = int(self.get_parameter('max_relations').value)

        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.objects = []
        self.next_id = 0
        self.robot = None

        self.json_pub = self.create_publisher(String, '/scene_graph/json', 1)
        self.marker_pub = self.create_publisher(MarkerArray, '/scene_graph/markers', 1)
        self.create_subscription(Detection3DArray,
                                 self.get_parameter('detections_topic').value,
                                 self.on_detections, 10)
        self.create_subscription(Odometry, self.get_parameter('pose_topic').value,
                                 self.on_pose, 10)
        self.create_timer(float(self.get_parameter('publish_period').value), self.publish)
        self.get_logger().info(
            f'scene graph in {self.map_frame}: association {self.assoc} m, '
            f'confirm at {self.min_obs} observations')

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.robot = (p.x, p.y, yaw)

    def _to_map(self, header, pose):
        """Detections arrive in the optical frame; the graph lives in `map`."""
        if header.frame_id == self.map_frame:
            return pose.position.x, pose.position.y, pose.position.z
        try:
            tf = self.buf.lookup_transform(self.map_frame, header.frame_id,
                                           rclpy.time.Time())
        except Exception:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        x, y, z = pose.position.x, pose.position.y, pose.position.z
        # rotate by q, then translate
        xx, yy, zz, ww = q.x, q.y, q.z, q.w
        rx = (1 - 2 * (yy * yy + zz * zz)) * x + 2 * (xx * yy - zz * ww) * y + 2 * (xx * zz + yy * ww) * z
        ry = 2 * (xx * yy + zz * ww) * x + (1 - 2 * (xx * xx + zz * zz)) * y + 2 * (yy * zz - xx * ww) * z
        rz = 2 * (xx * zz - yy * ww) * x + 2 * (yy * zz + xx * ww) * y + (1 - 2 * (xx * xx + yy * yy)) * z
        return rx + t.x, ry + t.y, rz + t.z

    def on_detections(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for det in msg.detections:
            if not det.results:
                continue
            hyp = det.results[0].hypothesis
            if hyp.score < self.min_score:
                continue
            xyz = self._to_map(msg.header, det.bbox.center)
            if xyz is None:
                continue
            x, y, z = xyz
            label = hyp.class_id or 'object'

            best, best_d = None, self.assoc
            for obj in self.objects:
                if obj.label != label:
                    continue
                d = math.dist((obj.x, obj.y, obj.z), (x, y, z))
                if d < best_d:
                    best, best_d = obj, d
            if best is None:
                self.objects.append(TrackedObject(self.next_id, label, x, y, z,
                                                  hyp.score, stamp))
                self.next_id += 1
            else:
                best.update(x, y, z, hyp.score, stamp)

    def prune(self, now):
        """Forget what has walked away, and keep the graph a bounded size."""
        keep = []
        for obj in self.objects:
            age = now - obj.last_seen
            limit = self.transient_s if obj.label in self.transient else self.forget_after
            if age <= limit:
                keep.append(obj)
        if len(keep) > self.max_objects:
            keep.sort(key=lambda o: o.last_seen, reverse=True)
            keep = keep[:self.max_objects]
        self.objects = keep

    def relations(self, confirmed):
        rels = []
        for i, a in enumerate(confirmed):
            if len(rels) >= self.max_relations:
                break
            for b in confirmed[i + 1:]:
                d = math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
                if d <= self.rel_d:
                    rels.append({'from': a.oid, 'to': b.oid, 'type': 'near',
                                 'distance': round(d, 2)})
                if abs(a.z - b.z) > 0.4 and math.dist((a.x, a.y), (b.x, b.y)) < 1.0:
                    hi, lo = (a, b) if a.z > b.z else (b, a)
                    rels.append({'from': hi.oid, 'to': lo.oid, 'type': 'above'})
        if self.robot is not None:
            rx, ry, ryaw = self.robot
            for obj in confirmed:
                bearing = math.atan2(obj.y - ry, obj.x - rx) - ryaw
                bearing = (bearing + math.pi) % (2 * math.pi) - math.pi
                if abs(bearing) < math.radians(75):
                    if len(rels) >= self.max_relations + 40:
                        break
                    rels.append({'from': 'robot', 'to': obj.oid,
                                 'type': 'left_of' if bearing > 0 else 'right_of',
                                 'bearing_deg': round(math.degrees(bearing), 1),
                                 'distance': round(math.dist((rx, ry), (obj.x, obj.y)), 2)})
        return rels

    def publish(self):
        self.prune(self.get_clock().now().nanoseconds * 1e-9)
        confirmed = [o for o in self.objects if o.n >= self.min_obs]
        doc = {
            'frame_id': self.map_frame,
            'stamp': self.get_clock().now().nanoseconds * 1e-9,
            'robot': None if self.robot is None else {
                'x': round(self.robot[0], 3), 'y': round(self.robot[1], 3),
                'yaw_deg': round(math.degrees(self.robot[2]), 1)},
            'objects': [o.as_dict() for o in confirmed],
            'relations': self.relations(confirmed),
            'unconfirmed': len(self.objects) - len(confirmed),
        }
        self.json_pub.publish(String(data=json.dumps(doc)))
        if self.save_path:
            tmp = self.save_path + '.tmp'
            with open(tmp, 'w') as f:
                json.dump(doc, f, indent=2)
            os.replace(tmp, self.save_path)

        markers = MarkerArray()
        # Clear first. RViz keeps every marker it has ever been sent until that
        # id is deleted, so dropping an object from the array leaves its sphere
        # and label on screen for ever -- which is what "it never forgets
        # anyone" looked like on 2026-09-16, even after the graph itself had
        # pruned them.
        clear = Marker()
        clear.header.frame_id = self.map_frame
        clear.header.stamp = self.get_clock().now().to_msg()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for obj in confirmed:
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns, m.id, m.type, m.action = 'objects', obj.oid, Marker.SPHERE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = obj.x, obj.y, obj.z
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.3
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.8, 0.3, 0.9
            markers.markers.append(m)

            t = Marker()
            t.header = m.header
            t.ns, t.id, t.type, t.action = 'labels', obj.oid, Marker.TEXT_VIEW_FACING, Marker.ADD
            t.pose.position.x, t.pose.position.y = obj.x, obj.y
            t.pose.position.z = obj.z + 0.35
            t.pose.orientation.w = 1.0
            t.scale.z = 0.25
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f'{obj.label} #{obj.oid} ({obj.n})'
            markers.markers.append(t)

        for i, rel in enumerate(r for r in doc['relations'] if r['type'] == 'near'):
            a = next(o for o in confirmed if o.oid == rel['from'])
            b = next(o for o in confirmed if o.oid == rel['to'])
            e = Marker()
            e.header.frame_id = self.map_frame
            e.header.stamp = self.get_clock().now().to_msg()
            e.ns, e.id, e.type, e.action = 'relations', i, Marker.LINE_LIST, Marker.ADD
            e.scale.x = 0.02
            e.color.r, e.color.g, e.color.b, e.color.a = 0.9, 0.9, 0.2, 0.6
            e.points = [Point(x=a.x, y=a.y, z=a.z), Point(x=b.x, y=b.y, z=b.z)]
            e.pose.orientation.w = 1.0
            markers.markers.append(e)
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = SceneGraph()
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
