"""Phase 7 groundwork: record a 3D Gaussian Splatting / NeRF dataset from the sim.

Training a splat needs posed images. Reconstructing poses from images (COLMAP) is
the slow, failure-prone half of the pipeline — and a simulator hands you the
exact answer for free. This node writes a dataset in the `transforms.json` layout
that nerfstudio, gsplat and most 3DGS implementations read directly:

    images/frame_00001.png ...
    transforms.json          # intrinsics + one camera-to-world matrix per frame

    ros2 run go2_perception gsplat_recorder --ros-args \\
        -p use_sim_time:=true -p output_dir:=~/go2_gsplat/run1 \\
        -p min_translation:=0.15 -p min_rotation_deg:=10.0

Frames are only kept when the camera has actually moved (default 15 cm or 10°),
because a thousand images of the same viewpoint teach a splat nothing and cost
minutes of training.

The pose is the *ground-truth* camera pose: `/ground_truth/odom` (map -> base_link)
composed with the static base_link -> optical frame from TF, then converted from
the ROS optical convention (X right, Y down, Z forward) to the OpenGL/NeRF
convention (X right, Y up, Z backward) that transforms.json expects. Getting that
conversion wrong is the classic reason a splat trains to mush.
"""

import json
import math
import os
import threading

import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

# ROS optical (X right, Y down, Z forward) -> OpenGL (X right, Y up, Z back)
OPTICAL_TO_OPENGL = np.diag([1.0, -1.0, -1.0, 1.0])


def quat_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ])


class GsplatRecorder(Node):

    def __init__(self):
        super().__init__('gsplat_recorder')
        self.declare_parameter('image_topic', '/rgb_image')
        self.declare_parameter('camera_info_topic', '/d455/camera_info')
        self.declare_parameter('pose_topic', '/ground_truth/odom')
        self.declare_parameter('optical_frame', 'd455_camera_depth_optical_frame')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('output_dir', os.path.expanduser('~/go2_gsplat/run1'))
        self.declare_parameter('min_translation', 0.15)      # m
        self.declare_parameter('min_rotation_deg', 10.0)
        self.declare_parameter('max_frames', 600)

        self.out = os.path.expanduser(self.get_parameter('output_dir').value)
        self.img_dir = os.path.join(self.out, 'images')
        os.makedirs(self.img_dir, exist_ok=True)
        self.min_t = float(self.get_parameter('min_translation').value)
        self.min_r = math.radians(float(self.get_parameter('min_rotation_deg').value))
        self.max_frames = int(self.get_parameter('max_frames').value)
        self.optical_frame = self.get_parameter('optical_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.bridge = CvBridge()
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.lock = threading.Lock()
        self.pose = None
        self.info = None
        self.frames = []
        self.last_kept = None
        self.base_to_cam = None

        sensor_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=2,
                                reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, self.get_parameter('pose_topic').value,
                                 self.on_pose, 10)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.on_info, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.on_image, sensor_qos)
        self.get_logger().info(f'recording posed frames to {self.out}')

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        T = np.eye(4)
        T[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
        T[:3, 3] = (p.x, p.y, p.z)
        with self.lock:
            self.pose = T

    def on_info(self, msg):
        if self.info is None:
            self.info = msg
            self.get_logger().info(
                f'intrinsics fx={msg.k[0]:.1f} fy={msg.k[4]:.1f} '
                f'cx={msg.k[2]:.1f} cy={msg.k[5]:.1f} ({msg.width}x{msg.height})')

    def _lookup_base_to_cam(self):
        if self.base_to_cam is not None:
            return self.base_to_cam
        try:
            tf = self.buf.lookup_transform(self.base_frame, self.optical_frame,
                                           rclpy.time.Time())
        except Exception:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        T = np.eye(4)
        T[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
        T[:3, 3] = (t.x, t.y, t.z)
        self.base_to_cam = T
        return T

    def on_image(self, msg):
        if self.info is None or len(self.frames) >= self.max_frames:
            return
        with self.lock:
            pose = None if self.pose is None else self.pose.copy()
        if pose is None:
            return
        base_to_cam = self._lookup_base_to_cam()
        if base_to_cam is None:
            return

        cam = pose @ base_to_cam            # camera-to-world, ROS optical axes

        if self.last_kept is not None:
            d = np.linalg.norm(cam[:3, 3] - self.last_kept[:3, 3])
            R = self.last_kept[:3, :3].T @ cam[:3, :3]
            ang = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))
            if d < self.min_t and ang < self.min_r:
                return

        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:                       # noqa: BLE001
            self.get_logger().warn(f'cannot convert image: {exc}')
            return

        import cv2
        name = f'frame_{len(self.frames):05d}.png'
        cv2.imwrite(os.path.join(self.img_dir, name), img)
        self.frames.append({
            'file_path': f'images/{name}',
            'transform_matrix': (cam @ OPTICAL_TO_OPENGL).tolist(),
        })
        self.last_kept = cam
        if len(self.frames) % 25 == 0:
            self.get_logger().info(f'{len(self.frames)} frames kept')
        self.write()

    def write(self):
        if self.info is None or not self.frames:
            return
        k = self.info.k
        w, h = self.info.width, self.info.height
        doc = {
            'camera_model': 'OPENCV',
            'fl_x': float(k[0]), 'fl_y': float(k[4]),
            'cx': float(k[2]), 'cy': float(k[5]),
            'w': int(w), 'h': int(h),
            'k1': 0.0, 'k2': 0.0, 'p1': 0.0, 'p2': 0.0,
            'camera_angle_x': 2.0 * math.atan(w / (2.0 * float(k[0]))),
            'applied_transform': 'ground_truth_from_simulator',
            'frames': self.frames,
        }
        tmp = os.path.join(self.out, 'transforms.json.tmp')
        with open(tmp, 'w') as f:
            json.dump(doc, f, indent=2)
        os.replace(tmp, os.path.join(self.out, 'transforms.json'))


def main(args=None):
    rclpy.init(args=args)
    node = GsplatRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.write()
        node.get_logger().info(f'wrote {len(node.frames)} frames to {node.out}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
