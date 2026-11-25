import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'go2_voice'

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
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nhan Huynh',
    maintainer_email='huynhlethanhnhan2006@gmail.com',
    description='GoVoice bridge for the Go2 sim: Vietnamese intent parsing, safety layer, fuzz and latency test harness.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'intent_parser = go2_voice.intent_parser_node:main',
            'safety_layer = go2_voice.safety_layer:main',
            'fuzz_test = go2_voice.fuzz_test:main',
            'latency_probe = go2_voice.latency_probe:main',
        ],
    },
)
