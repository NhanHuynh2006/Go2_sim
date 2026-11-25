import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'go2_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nhan Huynh',
    maintainer_email='huynhlethanhnhan2006@gmail.com',
    description='GPS/IMU/leg-odometry fusion and trajectory evaluation for the Unitree Go2 simulation.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gps_covariance_relay = go2_localization.gps_covariance_relay:main',
            'ground_truth_odom = go2_localization.ground_truth_odom:main',
            'traj_logger = go2_localization.traj_logger:main',
            'waypoint_driver = go2_localization.waypoint_driver:main',
            'pointcloud_to_scan = go2_localization.pointcloud_to_scan:main',
            'cloud_timestamper = go2_localization.cloud_timestamper:main',
            'odom_degrader = go2_localization.odom_degrader:main',
            'slam_eval = go2_localization.slam_eval:main',
            'analyze_traj = go2_localization.analyze_traj:main',
            'run_experiments = go2_localization.run_experiments:main',
            'map_localizer = go2_localization.map_localizer:main',
            'map_localizer3d = go2_localization.map_localizer3d:main',
            'lidar_odometry = go2_localization.lidar_odometry:main',
            'odom_carrier = go2_localization.lidar_odometry:main_carrier',
        ],
    },
)
