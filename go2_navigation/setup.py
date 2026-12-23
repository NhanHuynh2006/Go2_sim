import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'go2_navigation'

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
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nhan Huynh',
    maintainer_email='huynhlethanhnhan2006@gmail.com',
    description='Nav2 configuration and GPS waypoint following for the Go2 sim.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gps_waypoint_follower = go2_navigation.gps_waypoint_follower:main',
            'cmd_vel_calibrator = go2_navigation.cmd_vel_calibrator:main',
            'tour_driver = go2_navigation.tour_driver:main',
            'cmd_smoother = go2_navigation.cmd_smoother:main',
            'terrain_map = go2_navigation.terrain_map:main',
        ],
    },
)
