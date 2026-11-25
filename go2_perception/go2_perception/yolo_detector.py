#!/usr/bin/env python3
"""YOLO on a colour image stream -> vision_msgs/Detection2DArray.

    ros2 run go2_perception yolo_detector --ros-args -p model:=yolo11n.engine

Works on the simulated camera and on the RealSense on the real Go2. On the
robot the model is a TensorRT FP16 engine built on the Orin itself
(``~/go2_models/export.sh``): engines are specific to the GPU and TensorRT
version that built them, so one built on a laptop will not load there.

Deliberately a thin wrapper: it publishes plain Detection2DArray, so
detection_range (or any other consumer) never has to know which detector ran.
For the operator's twin it also publishes the frame with the boxes drawn, as a
small JPEG at a low rate -- the only image from this node meant to cross Wi-Fi.

``ultralytics`` is not a ROS dependency. On the Orin install it with
``--no-deps``: a plain ``pip install ultralytics`` replaces NVIDIA's CUDA build
of PyTorch with a CPU-only one from PyPI, and the GPU silently disappears.
"""

# array.array, not bytes: on Foxy, assigning bytes to a uint8[] message field
# validates every element in Python -- measured 182 ms for one 640x480 colour
# image, against 0.2 ms for array.array. It held the camera to 3 Hz.
import array
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from go2_perception import camera_geometry as cg


def image_to_bgr(msg):
    """sensor_msgs/Image -> (H, W, 3) BGR array, without cv_bridge.

    cv_bridge on the robot's Foxy is built against an older numpy than the one
    ultralytics needs; decoding the three encodings that occur here by hand
    avoids the whole question.
    """
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('bgr8', 'rgb8'):
        img = data.reshape(msg.height, msg.width, 3)
        return img[:, :, ::-1] if msg.encoding == 'rgb8' else img
    if msg.encoding in ('bgra8', 'rgba8'):
        img = data.reshape(msg.height, msg.width, 4)[:, :, :3]
        return img[:, :, ::-1] if msg.encoding == 'rgba8' else img
    raise ValueError('unsupported encoding %s' % msg.encoding)


class YoloDetector(Node):

    def __init__(self, model, model_name):
        super().__init__('yolo_detector')
        self.declare_parameter('image_topic', '/d455/image')
        self.declare_parameter('output_topic', '/detections')
        self.declare_parameter('confidence', 0.4)
        self.declare_parameter('classes', [-1])     # [-1] = all COCO classes
        self.declare_parameter('max_rate', 10.0)    # Hz
        self.declare_parameter('image_size', 640)
        self.declare_parameter('preview_topic', '')  # '' = no annotated preview
        self.declare_parameter('preview_rate', 4.0)
        self.declare_parameter('preview_width', 640)
        self.declare_parameter('preview_quality', 80)

        self.model = model
        self.model_name = model_name
        self.conf = float(self.get_parameter('confidence').value)
        classes = [int(c) for c in self.get_parameter('classes').value if int(c) >= 0]
        self.classes = classes or None
        self.period = 1.0 / max(float(self.get_parameter('max_rate').value), 1e-3)
        self.imgsz = int(self.get_parameter('image_size').value)
        self.preview_period = 1.0 / max(float(self.get_parameter('preview_rate').value), 0.1)
        self.preview_width = int(self.get_parameter('preview_width').value)
        self.preview_quality = int(self.get_parameter('preview_quality').value)
        self.last = 0.0
        self.last_preview = 0.0
        self.inference_ms = []
        self.count = 0

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=2,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(
            Detection2DArray, self.get_parameter('output_topic').value, 10)
        preview = str(self.get_parameter('preview_topic').value)
        self.pub_preview = (self.create_publisher(CompressedImage, preview, qos)
                            if preview else None)
        self.pub_status = self.create_publisher(String, '/go2/detector/status', 1)
        self.sub = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.cb, qos)
        self.create_timer(1.0, self.publish_status)
        self.get_logger().info(
            f'YOLO {model_name} on {self.get_parameter("image_topic").value} '
            f'-> {self.get_parameter("output_topic").value} at <= {1 / self.period:.1f} Hz')

    def cb(self, msg: Image):
        now = time.monotonic()
        if now - self.last < self.period:
            return
        self.last = now

        try:
            frame = image_to_bgr(msg)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=10.0)
            return
        start = time.monotonic()
        results = self.model.predict(frame, conf=self.conf, classes=self.classes,
                                     imgsz=self.imgsz, verbose=False)
        self.inference_ms.append(1000.0 * (time.monotonic() - start))
        self.inference_ms = self.inference_ms[-30:]
        self.count += 1

        out = Detection2DArray()
        out.header = msg.header
        boxes = []
        for res in results:
            names = res.names
            for box in res.boxes:
                xyxy = np.asarray(box.xyxy[0].tolist(), dtype=float)
                label = str(names[int(box.cls[0])])
                score = float(box.conf[0])
                det = Detection2D()
                det.header = msg.header
                cg.set_center(det.bbox, (xyxy[0] + xyxy[2]) / 2.0, (xyxy[1] + xyxy[3]) / 2.0)
                det.bbox.size_x = float(xyxy[2] - xyxy[0])
                det.bbox.size_y = float(xyxy[3] - xyxy[1])
                hyp = ObjectHypothesisWithPose()
                cg.set_hypothesis(hyp, label, score)
                det.results.append(hyp)
                out.detections.append(det)
                boxes.append((xyxy, label, score))
        self.pub.publish(out)

        if self.pub_preview is not None and now - self.last_preview >= self.preview_period:
            self.last_preview = now
            self.publish_preview(frame, boxes, msg.header)

    def publish_preview(self, frame, boxes, header):
        try:
            import cv2
        except ImportError:
            return
        img = frame.copy()
        for xyxy, label, score in boxes:
            colour = (40, 60, 255) if label == 'person' else (255, 200, 40)
            p1 = (int(xyxy[0]), int(xyxy[1]))
            p2 = (int(xyxy[2]), int(xyxy[3]))
            cv2.rectangle(img, p1, p2, colour, 2)
            cv2.putText(img, '%s %.0f%%' % (label, 100 * score), (p1[0], max(12, p1[1] - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)
        if self.preview_width < img.shape[1]:          # never upscale: that only adds blur
            scale = self.preview_width / float(img.shape[1])
            img = cv2.resize(img, (self.preview_width, int(img.shape[0] * scale)),
                             interpolation=cv2.INTER_AREA)
        ok, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.preview_quality])
        if ok:
            msg = CompressedImage()
            msg.header = header
            msg.format = 'jpeg'
            msg.data = array.array('B', jpeg.tobytes())
            self.pub_preview.publish(msg)

    def publish_status(self):
        import json
        ms = self.inference_ms
        self.pub_status.publish(String(data=json.dumps({
            'model': self.model_name,
            'inference_ms': round(float(np.median(ms)), 1) if ms else None,
            'frames': self.count,
        })))


def main():
    # TensorRT 8.5 (JetPack 5) still calls np.bool, an alias numpy 1.24 removed;
    # loading an .engine then dies inside tensorrt.nptype. Restoring the alias
    # is the whole fix, and cheaper than pinning numpy back and re-testing
    # scipy, pyrealsense2 and the localiser against it.
    if 'bool' not in np.__dict__:
        np.bool = bool
    try:
        from ultralytics import YOLO
    except ImportError:
        print('ultralytics is not installed — this node needs it:\n'
              '    pip3 install --user --no-deps ultralytics   # on the Orin: keep --no-deps\n'
              'The rest of the perception pipeline works without it.', file=sys.stderr)
        raise SystemExit(1)

    rclpy.init()
    bootstrap = rclpy.create_node('yolo_detector_bootstrap')
    bootstrap.declare_parameter('model', 'yolov8n.pt')
    model_path = os.path.expanduser(str(bootstrap.get_parameter('model').value))
    bootstrap.destroy_node()

    # A TensorRT engine is only loadable where it was built; fall back to the
    # .pt beside it rather than refusing to see anything.
    if model_path.endswith('.engine') and not os.path.exists(model_path):
        fallback = model_path[:-len('.engine')] + '.pt'
        print('no engine at %s, using %s' % (model_path, fallback), file=sys.stderr)
        model_path = fallback
    model = YOLO(model_path, task='detect')
    node = YoloDetector(model, os.path.basename(model_path))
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
