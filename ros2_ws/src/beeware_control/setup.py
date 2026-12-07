import os
from glob import glob
from setuptools import setup

package_name = 'beeware_control'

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
    description='Pilotage BeeWare : manual assisté (gaz direct, maintien si manches relâchés), hover PID, suivi ArUco 3 cm à 3 m, vers PX4 Offboard.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'flight_controller_node = beeware_control.flight_controller_node:main',
        ],
    },
)
