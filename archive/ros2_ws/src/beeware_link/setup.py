import os
from glob import glob
from setuptools import setup

package_name = 'beeware_link'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Henry-Léo Martin',
    description='Pont MAVLink complet UART <-> ROS 2 : toutes les données de la Pixhawk, bien rangées.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mavlink_bridge_node = beeware_link.mavlink_bridge_node:main',
            'mavlink_cli = beeware_link.mavlink_cli:main',
            'dashboard_node = beeware_link.dashboard_node:main',
        ],
    },
)
