import os
from glob import glob
from setuptools import setup

package_name = 'beeware_vision'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Henry-Léo Martin',
    description='Vision BeeWare : détection ArUco + estimation de distance (calibration), pont UDP->ROS, stream MJPEG FPV. aruco_detector.py tourne avec le Python système (picamera2).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'vision_bridge_node = beeware_vision.vision_bridge_node:main',
            'calibrate_camera = beeware_vision.calibrate_camera:main',
            'generate_aruco = beeware_vision.generate_aruco:main',
        ],
    },
)
