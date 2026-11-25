import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'go2_bringup'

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
            glob('config/*.yaml') + glob('config/fastdds_*.xml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nhan Huynh',
    maintainer_email='huynhlethanhnhan2006@gmail.com',
    description='One bringup for simulation and the real Go2: same topics, same frames, one launch argument.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'topic_adapter = go2_bringup.topic_adapter:main',
            'interface_check = go2_bringup.interface_check:main',
            'twin_tf = go2_bringup.twin_tf:main',
            'dashboard = go2_bringup.dashboard:main',
            'twin_relay = go2_bringup.twin_relay:main',
        ],
    },
)
