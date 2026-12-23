import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'go2_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml') + glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nhan Huynh',
    maintainer_email='huynhlethanhnhan2006@gmail.com',
    description='Depth-camera verification, realistic depth noise and detection-to-3D range estimation for the Go2 sim.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'depth_verify = go2_perception.depth_verify:main',
            'depth_noise = go2_perception.depth_noise:main',
            'detection_range = go2_perception.detection_range:main',
            'yolo_detector = go2_perception.yolo_detector:main',
            'scene_graph = go2_perception.scene_graph:main',
            'detection_eval = go2_perception.detection_eval:main',
            'gsplat_recorder = go2_perception.gsplat_recorder:main',
            'realsense_node = go2_perception.realsense_node:main',
            'camera_calibrate = go2_perception.camera_calibrate:main',
            'system_monitor = go2_perception.system_monitor:main',
            'viz_relay = go2_perception.viz_relay:main',
            'ouster_node = go2_perception.ouster_node:main',
            'lidar_calibrate = go2_perception.lidar_calibrate:main',
            'lidar_merge = go2_perception.lidar_merge:main',
            'imu_bias = go2_perception.imu_bias:main',
        ],
    },
)
