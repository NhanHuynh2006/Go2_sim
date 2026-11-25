#!/usr/bin/env python3
"""Lift 2D detections to 3D using the depth image.

    /detections (vision_msgs/Detection2DArray) + /d455/depth_image + /d455/camera_info
        -> /detections_3d (vision_msgs/Detection3DArray)

The range of a detection is the median of the valid depth pixels inside the
central part of its box (outer border trimmed, since box edges usually contain
background). Median rather than mean: one background pixel at 20 m ruins a mean.

In the simulation the true object positions are known, so the range error of this
estimator can be measured exactly — that is the point of doing detection in sim.
"""

import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import (
    BoundingBox3D,
    Detection2DArray,
    Detection3D,
    Detection3DArray,
    ObjectHypothesisWithPose,
)
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
import json

from go2_perception import camera_geometry as cg


class DetectionRange(Node):

    def __init__(self):
        super().__init__('detection_range')
        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('depth_topic', '/d455/depth_image')
        self.declare_parameter('camera_info_topic', '/d455/camera_info')
        self.declare_parameter('output_topic', '/detections_3d')
        # The Gazebo RGBD sensor stamps camera_info and the depth image with the
        # *body* camera frame (gz_frame_id = d455_camera_link, X forward), but the
        # positions computed below follow the REP-103 optical convention
        # (Z forward, X right). Publishing them under the body frame would rotate
        # every detection by 90 deg, so label them with the optical frame instead.
        self.declare_parameter('output_frame', 'd455_camera_depth_optical_frame')
        self.declare_parameter('box_shrink', 0.25)      # trim 25% off each side
        self.declare_parameter('min_valid_pixels', 20)
        self.declare_parameter('max_depth_age', 0.3)    # s
        # On the real robot: express detections in base_link through the
        # calibrated camera mount, so the planner can use them without a TF
        # lookup, and publish labelled markers for the twin. Empty keeps the
        # simulation's behaviour (optical frame, no markers).
        self.declare_parameter('target_frame', '')
        self.declare_parameter('extrinsic_file',
                               os.path.expanduser('~/go2_maps/camera_extrinsic.txt'))
        self.declare_parameter('markers_topic', '/go2/detections/markers')

        self.shrink = float(self.get_parameter('box_shrink').value)
        self.min_pixels = int(self.get_parameter('min_valid_pixels').value)
        self.max_age = float(self.get_parameter('max_depth_age').value)
        self.target_frame = str(self.get_parameter('target_frame').value)
        self.extrinsic = cg.load_extrinsic(str(self.get_parameter('extrinsic_file').value))
        self.markers = (self.create_publisher(
            MarkerArray, str(self.get_parameter('markers_topic').value), 10)
            if self.target_frame else None)
        # The same detections as JSON, for anything on a different ROS release.
        # vision_msgs and visualization_msgs both changed shape after Foxy (the
        # robot), so the operator's laptop cannot decode either when they come
        # from the robot -- RViz logged "Fast CDR exception deserializing Marker"
        # and drew nothing. A string decodes everywhere; go2_bringup twin_relay
        # turns it back into markers and Detection3DArray on the laptop.
        self.json_pub = (self.create_publisher(String, '/go2/detections_3d/json', 10)
                         if self.target_frame else None)

        self.info = None
        self.depth = None
        self.depth_stamp = 0.0

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self._info_cb, qos)
        self.create_subscription(Image, self.get_parameter('depth_topic').value,
                                 self._depth_cb, qos)
        self.create_subscription(Detection2DArray,
                                 self.get_parameter('detections_topic').value,
                                 self._det_cb, 10)
        self.pub = self.create_publisher(
            Detection3DArray, self.get_parameter('output_topic').value, 10)

    def _info_cb(self, msg):
        self.info = msg

    def _depth_cb(self, msg):
        if msg.encoding == '32FC1':
            self.depth = np.frombuffer(msg.data, dtype=np.float32).reshape(
                msg.height, msg.width)
        elif msg.encoding == '16UC1':
            self.depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                msg.height, msg.width).astype(np.float32) / 1000.0
        else:
            self.get_logger().warning(f'unsupported depth encoding {msg.encoding}', once=True)
            return
        self.depth_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.depth_frame = msg.header.frame_id

    def _det_cb(self, msg: Detection2DArray):
        if self.depth is None or self.info is None:
            self.get_logger().warning('no depth/camera_info yet', throttle_duration_sec=5.0)
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if abs(stamp - self.depth_stamp) > self.max_age:
            self.get_logger().warning(
                f'depth is {abs(stamp - self.depth_stamp):.2f} s away from the detection',
                throttle_duration_sec=5.0)

        fx, fy = self.info.k[0], self.info.k[4]
        cx, cy = self.info.k[2], self.info.k[5]
        h, w = self.depth.shape

        out = Detection3DArray()
        out.header = msg.header
        out.header.frame_id = (self.target_frame
                               or self.get_parameter('output_frame').value
                               or self.info.header.frame_id or msg.header.frame_id)
        marks = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        marks.markers.append(clear)

        for det in msg.detections:
            bb = det.bbox
            bu, bv = cg.get_center(bb)
            half_w = bb.size_x * 0.5 * (1.0 - self.shrink)
            half_h = bb.size_y * 0.5 * (1.0 - self.shrink)
            u0 = int(max(0, bu - half_w))
            u1 = int(min(w, bu + half_w))
            v0 = int(max(0, bv - half_h))
            v1 = int(min(h, bv + half_h))
            if u1 <= u0 or v1 <= v0:
                continue

            patch = self.depth[v0:v1, u0:u1]
            valid = patch[np.isfinite(patch) & (patch > 0.0)]
            if len(valid) < self.min_pixels:
                self.get_logger().debug('detection has too few valid depth pixels')
                continue
            z = float(np.median(valid))

            # Optical frame convention (REP-103): x right, y down, z forward.
            u, v = bu, bv
            x = (u - cx) * z / fx
            y = (v - cy) * z / fy
            size = (bb.size_x * z / fx, bb.size_y * z / fy,
                    float(np.percentile(valid, 90) - np.percentile(valid, 10)) or 0.1)
            if self.target_frame:
                # optical -> base_link through the mount; box axes follow the
                # body: x = depth extent, y = width, z = height.
                x, y, z = (float(c) for c in
                           cg.optical_to_base(np.array([[x, y, z]]), self.extrinsic)[0])
                size = (size[2], size[0], size[1])

            d3 = Detection3D()
            d3.header = out.header
            d3.results = []
            for r in det.results:
                hyp = ObjectHypothesisWithPose()
                cg.set_hypothesis(hyp, *cg.get_hypothesis(r))
                d3.results.append(hyp)
            for r in d3.results:
                r.pose.pose.position.x = x
                r.pose.pose.position.y = y
                r.pose.pose.position.z = z
                r.pose.pose.orientation.w = 1.0
            box = BoundingBox3D()
            box.center.position.x = x
            box.center.position.y = y
            box.center.position.z = z
            box.center.orientation.w = 1.0
            box.size.x, box.size.y, box.size.z = size
            d3.bbox = box
            out.detections.append(d3)
            if self.markers is not None and d3.results:
                self.add_markers(marks, out.header, len(out.detections), x, y, z, size,
                                 *cg.get_hypothesis(d3.results[0]))

        self.pub.publish(out)
        if self.markers is not None:
            self.markers.publish(marks)
        if self.json_pub is not None:
            items = []
            for d3 in out.detections:
                label, score = cg.get_hypothesis(d3.results[0]) if d3.results else ('?', 0.0)
                c, z = d3.bbox.center.position, d3.bbox.size
                items.append({'label': label, 'score': round(score, 3),
                              'x': round(c.x, 3), 'y': round(c.y, 3), 'z': round(c.z, 3),
                              'sx': round(z.x, 3), 'sy': round(z.y, 3), 'sz': round(z.z, 3)})
            self.json_pub.publish(String(data=json.dumps({
                'frame': out.header.frame_id,
                'stamp': out.header.stamp.sec + out.header.stamp.nanosec * 1e-9,
                'detections': items})))

    @staticmethod
    def add_markers(marks, header, idx, x, y, z, size, label, score):
        person = label == 'person'
        colour = (1.0, 0.25, 0.2) if person else (0.2, 0.8, 1.0)
        box = Marker()
        box.header = header
        box.ns, box.id, box.type, box.action = 'boxes', idx, Marker.CUBE, Marker.ADD
        box.pose.position.x, box.pose.position.y, box.pose.position.z = x, y, z
        box.pose.orientation.w = 1.0
        box.scale.x, box.scale.y, box.scale.z = (max(0.1, float(v)) for v in size)
        box.color.r, box.color.g, box.color.b, box.color.a = colour + (0.35,)
        marks.markers.append(box)
        text = Marker()
        text.header = header
        text.ns, text.id, text.type, text.action = 'labels', idx, Marker.TEXT_VIEW_FACING, Marker.ADD
        text.pose.position.x, text.pose.position.y = x, y
        text.pose.position.z = z + max(0.1, float(size[2])) * 0.5 + 0.15
        text.pose.orientation.w = 1.0
        text.scale.z = 0.18
        text.color.r, text.color.g, text.color.b, text.color.a = colour + (1.0,)
        dist = (x * x + y * y) ** 0.5
        text.text = '%s %.0f%%  %.1f m' % (label, 100 * score, dist)
        marks.markers.append(text)


def main():
    rclpy.init()
    node = DetectionRange()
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
