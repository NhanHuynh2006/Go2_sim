#!/usr/bin/env python3
"""Rebuild, on the laptop, the messages that cannot cross from the robot.

    ros2 run go2_bringup twin_relay

The robot runs ROS 2 Foxy; the operator's laptop runs a current release.
Most messages are identical across the two and pass straight through DDS --
Odometry, PointCloud2, Path, String, TF. Two families are not:

* ``visualization_msgs/Marker`` gained texture and mesh fields after Foxy.
  RViz here logged "Fast CDR exception deserializing message of type Marker"
  and drew nothing that the robot sent.
* ``vision_msgs`` changed ``ObjectHypothesisWithPose`` and ``BoundingBox2D``
  between its Foxy release and the current one.

So the robot sends those as JSON (``/go2/detections_3d/json`` from
detection_range), and this node turns them back into this release's own types:

    /go2/detections_3d/json -> /go2/detections/markers_twin   (MarkerArray, RViz)
                            -> /go2/detections_3d/twin        (Detection3DArray, scene_graph)
"""

import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray


class TwinRelay(Node):

    def __init__(self):
        super().__init__('twin_relay')
        self.markers = self.create_publisher(MarkerArray, '/go2/detections/markers_twin', 10)
        self.detections = self.create_publisher(Detection3DArray, '/go2/detections_3d/twin', 10)
        self.create_subscription(String, '/go2/detections_3d/json', self.on_json, 10)

    def on_json(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        stamp = self.get_clock().now().to_msg()
        frame = data.get('frame', 'base_link')

        out = Detection3DArray()
        out.header.stamp, out.header.frame_id = stamp, frame
        marks = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        marks.markers.append(clear)

        for i, d in enumerate(data.get('detections', [])):
            det = Detection3D()
            det.header = out.header
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = str(d['label'])
            hyp.hypothesis.score = float(d['score'])
            hyp.pose.pose.position.x, hyp.pose.pose.position.y = d['x'], d['y']
            hyp.pose.pose.position.z = d['z']
            hyp.pose.pose.orientation.w = 1.0
            det.results.append(hyp)
            det.bbox.center.position.x, det.bbox.center.position.y = d['x'], d['y']
            det.bbox.center.position.z = d['z']
            det.bbox.center.orientation.w = 1.0
            det.bbox.size.x, det.bbox.size.y, det.bbox.size.z = d['sx'], d['sy'], d['sz']
            out.detections.append(det)
            marks.markers.extend(self.draw(out.header, i, d))

        self.detections.publish(out)
        self.markers.publish(marks)

    @staticmethod
    def draw(header, idx, d):
        person = d['label'] == 'person'
        colour = (1.0, 0.25, 0.2) if person else (0.2, 0.8, 1.0)
        box = Marker()
        box.header = header
        box.ns, box.id, box.type, box.action = 'boxes', idx, Marker.CUBE, Marker.ADD
        box.pose.position.x, box.pose.position.y, box.pose.position.z = d['x'], d['y'], d['z']
        box.pose.orientation.w = 1.0
        box.scale.x, box.scale.y, box.scale.z = (max(0.1, float(d[k])) for k in ('sx', 'sy', 'sz'))
        box.color.r, box.color.g, box.color.b = colour
        box.color.a = 0.35
        box.lifetime.nanosec = 600_000_000
        text = Marker()
        text.header = header
        text.ns, text.id, text.type, text.action = 'labels', idx, Marker.TEXT_VIEW_FACING, Marker.ADD
        text.pose.position.x, text.pose.position.y = d['x'], d['y']
        text.pose.position.z = d['z'] + max(0.1, float(d['sz'])) * 0.5 + 0.15
        text.pose.orientation.w = 1.0
        text.scale.z = 0.18
        text.color.r, text.color.g, text.color.b = colour
        text.color.a = 1.0
        text.text = '%s %.0f%%  %.1f m' % (d['label'], 100 * d['score'],
                                           (d['x'] ** 2 + d['y'] ** 2) ** 0.5)
        text.lifetime.nanosec = 600_000_000
        return [box, text]


def main(args=None):
    rclpy.init(args=args)
    node = TwinRelay()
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
