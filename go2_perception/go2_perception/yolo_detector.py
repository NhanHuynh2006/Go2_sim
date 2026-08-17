#!/usr/bin/env python3
"""YOLO detection on the simulated RGB stream -> vision_msgs/Detection2DArray.

    pip install ultralytics            # not a ROS dependency, install it yourself
    ros2 run go2_perception yolo_detector --ros-args -p model:=yolov8n.pt

Deliberately a thin wrapper: it publishes plain Detection2DArray, so
detection_range (or any other consumer) never has to know which detector ran.
If ultralytics is missing the node says so and exits instead of failing halfway
through the first callback.
"""

import sys

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class YoloDetector(Node):

    def __init__(self, model):
        super().__init__('yolo_detector')
        self.declare_parameter('image_topic', '/d455/image')
        self.declare_parameter('output_topic', '/detections')
        self.declare_parameter('confidence', 0.4)
        self.declare_parameter('classes', [])       # empty = all COCO classes
        self.declare_parameter('max_rate', 5.0)     # Hz, YOLO is slower than the camera

        self.model = model
        self.conf = float(self.get_parameter('confidence').value)
        self.classes = [int(c) for c in self.get_parameter('classes').value] or None
        self.period = 1.0 / max(float(self.get_parameter('max_rate').value), 1e-3)
        self.last = 0.0
        self.bridge = CvBridge()

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=2,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(
            Detection2DArray, self.get_parameter('output_topic').value, 10)
        self.sub = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.cb, qos)
        self.get_logger().info(
            f'YOLO on {self.get_parameter("image_topic").value} '
            f'-> {self.get_parameter("output_topic").value} at <= {1 / self.period:.1f} Hz')

    def cb(self, msg: Image):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last < self.period:
            return
        self.last = now

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        results = self.model.predict(frame, conf=self.conf, classes=self.classes,
                                     verbose=False)

        out = Detection2DArray()
        out.header = msg.header
        for res in results:
            names = res.names
            for box in res.boxes:
                xyxy = np.asarray(box.xyxy[0].tolist(), dtype=float)
                det = Detection2D()
                det.header = msg.header
                det.bbox.center.position.x = float((xyxy[0] + xyxy[2]) / 2.0)
                det.bbox.center.position.y = float((xyxy[1] + xyxy[3]) / 2.0)
                det.bbox.size_x = float(xyxy[2] - xyxy[0])
                det.bbox.size_y = float(xyxy[3] - xyxy[1])
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = str(names[int(box.cls[0])])
                hyp.hypothesis.score = float(box.conf[0])
                det.results.append(hyp)
                out.detections.append(det)
        self.pub.publish(out)


def main():
    try:
        from ultralytics import YOLO
    except ImportError:
        print('ultralytics is not installed — this node needs it:\n'
              '    pip install ultralytics\n'
              'The rest of the perception pipeline (depth_verify, depth_noise, '
              'detection_range) works without it.', file=sys.stderr)
        raise SystemExit(1)

    rclpy.init()
    bootstrap = rclpy.create_node('yolo_detector_bootstrap')
    bootstrap.declare_parameter('model', 'yolov8n.pt')
    model_path = bootstrap.get_parameter('model').value
    bootstrap.destroy_node()

    node = YoloDetector(YOLO(model_path))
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
