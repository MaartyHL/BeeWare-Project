#!/usr/bin/env python3
"""BeeWare Project - lancement de la simulation Gazebo Classic.

  ros2 launch beeware_sim sim.launch.py

Puis, pour le suivi ArUco virtuel avec le vrai contrôleur :
  ros2 launch beeware_bringup control.launch.py
  ros2 topic pub /beeware/mode_command std_msgs/String "{data: 'auto'}" -1
"""

import os

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_sim = get_package_share_directory('beeware_sim')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    prefix_sim = get_package_prefix('beeware_sim')

    world = os.path.join(pkg_sim, 'worlds', 'aruco_world.world')
    xacro_file = os.path.join(pkg_sim, 'urdf', 'drone.urdf.xacro')

    # Le plugin custom doit être trouvé par Gazebo, et les modèles BeeWare
    # (aruco_marker) par le moteur de modèles.
    gazebo_plugin_path = os.pathsep.join(
        [os.path.join(prefix_sim, 'lib'), os.environ.get('GAZEBO_PLUGIN_PATH', '')])
    gazebo_model_path = os.pathsep.join(
        [os.path.join(pkg_sim, 'models'), os.environ.get('GAZEBO_MODEL_PATH', '')])

    robot_description = Command(['xacro ', xacro_file])

    return LaunchDescription([
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', gazebo_plugin_path),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path),

        DeclareLaunchArgument('world', default_value=world),

        # Gazebo Classic + gazebo_ros_init / factory
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world')}.items(),
        ),

        # robot_description + robot_state_publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),

        # Spawne le drone dans le monde
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-entity', 'beeware_drone',
                       '-topic', 'robot_description',
                       '-x', '0.0', '-y', '0.0', '-z', '0.10'],
        ),

        # Pont : rates PX4 -> moteurs, odom -> /fmu/out, caméra -> ArUco
        Node(
            package='beeware_sim',
            executable='sim_bridge_node.py',
            output='screen',
        ),
    ])
