"""Lancement complet du drone BeeWare (sur la Pi, environnement ROS 2 sourcé).

Usage :
  ros2 launch beeware_bringup beeaware.launch.py
  ros2 launch beeware_bringup beeaware.launch.py bench_mode:=true mode:=manual
  ros2 launch beeware_bringup beeaware.launch.py bench_mode:=false mode:=hold
  ros2 launch beeware_bringup beeaware.launch.py mode:=auto              # hold puis suivi ArUco
  ros2 launch beeware_bringup beeaware.launch.py record:=true           # enregistre un ros2 bag
  ros2 launch beeware_bringup beeaware.launch.py start_link:=false      # si le pont tourne déjà
  ros2 launch beeware_bringup beeaware.launch.py start_vision:=false    # si la caméra tourne déjà

Ce launch démarre :
  1. le pont MAVLink (beeware_link)   : toutes les données Pixhawk -> /beeware/mavlink/*
  2. le dashboard (beeware_link)     : résumé temps réel -> /beeware/dashboard
  3. le pont vision (beeware_vision)  : UDP -> /beeware/vision/aruco_target + image ROS
  4. le détecteur ArUco (Python système, picamera2) si start_vision:=true
  5. le nœud de pilotage (beeware_control) : PID -> /fmu/in/vehicle_rates_setpoint
  6. option record:=true : ros2 bag compressé dans ~/BeeWare-Project/logs/
"""

import datetime

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Le dépôt sur la Pi : ~/BeeWare-Project/ros2_ws (voir README)
DEFAULT_VISION_SCRIPT = ('/home/martin/BeeWare-Project/ros2_ws/src/'
                         'beeware_vision/beeware_vision/aruco_detector.py')


def _make_bag_recorder(context):
    """Construit le process ros2 bag record avec un dossier daté au lancement."""
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = f'/home/martin/BeeWare-Project/logs/bag_{stamp}'
    topics = [
        '/beeware/mavlink/#', '/beeware/rc/#', '/beeware/link/#',
        '/beeware/control/#', '/beeware/mode', '/beeware/mode_command',
        '/beeware/vision/#', '/beeware/dashboard', '/fmu/#',
    ]
    return [ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', out,
             '--compression-mode', 'file', '--compression-format', 'zstd'] + topics,
        output='screen',
    )]


def generate_launch_description():
    bench_mode = LaunchConfiguration('bench_mode')
    mode = LaunchConfiguration('mode')
    pilot_style = LaunchConfiguration('pilot_style')
    start_link = LaunchConfiguration('start_link')
    start_vision = LaunchConfiguration('start_vision')
    start_dashboard = LaunchConfiguration('start_dashboard')
    record = LaunchConfiguration('record')
    vision_script = LaunchConfiguration('vision_script')

    link_params = PathJoinSubstitution(
        [FindPackageShare('beeware_link'), 'config', 'link.yaml'])
    control_params = PathJoinSubstitution(
        [FindPackageShare('beeware_control'), 'config', 'control.yaml'])

    # 1. Pont MAVLink : toutes les données de la Pixhawk, bien rangées dans ROS 2
    link_node = Node(
        package='beeware_link',
        executable='mavlink_bridge_node',
        name='mavlink_bridge_node',
        output='screen',
        parameters=[link_params],
        condition=IfCondition(start_link),
    )

    # 2. Dashboard temps réel : /beeware/dashboard (JSON, 5 Hz) pour le SSH
    dashboard_node = Node(
        package='beeware_link',
        executable='dashboard_node',
        name='dashboard_node',
        output='screen',
        condition=IfCondition(start_dashboard),
    )

    # 3. Pont vision : UDP -> topics ROS (cible ArUco + image compressée)
    vision_bridge_node = Node(
        package='beeware_vision',
        executable='vision_bridge_node',
        name='vision_bridge_node',
        output='screen',
    )

    # 4. Détecteur ArUco avec le Python SYSTÈME (picamera2).
    #    env -u PYTHONPATH -u LD_LIBRARY_PATH : indispensable pour ne pas hériter
    #    des site-packages de l'environnement ROS.
    vision_proc = ExecuteProcess(
        cmd=['env', '-u', 'PYTHONPATH', '-u', 'LD_LIBRARY_PATH',
             '/usr/bin/python3', vision_script],
        output='screen',
        condition=IfCondition(start_vision),
    )

    # 5. Nœud de pilotage (PID -> PX4 offboard)
    control_node = Node(
        package='beeware_control',
        executable='flight_controller_node',
        name='flight_controller_node',
        output='screen',
        parameters=[control_params,
                    {'bench_mode': bench_mode, 'mode': mode,
                     'pilot_style': pilot_style}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('bench_mode', default_value='true',
                              description='true = banc sans hélices, false = vol réel'),
        DeclareLaunchArgument('mode', default_value='manual',
                              description='manual | hold | auto (ArUco) | off'),
        DeclareLaunchArgument('pilot_style', default_value='stabilise',
                              description='stabilise (assiette) | direct (taux)'),
        DeclareLaunchArgument('start_link', default_value='true',
                              description='démarre aussi le pont MAVLink'),
        DeclareLaunchArgument('start_vision', default_value='true',
                              description='démarre aussi le détecteur ArUco (Python système)'),
        DeclareLaunchArgument('start_dashboard', default_value='true',
                              description='démarre aussi le dashboard /beeware/dashboard'),
        DeclareLaunchArgument('record', default_value='false',
                              description='true = enregistre un ros2 bag compressé'),
        DeclareLaunchArgument('vision_script', default_value=DEFAULT_VISION_SCRIPT,
                              description='chemin absolu de aruco_detector.py'),
        link_node,
        dashboard_node,
        vision_bridge_node,
        vision_proc,
        control_node,
        OpaqueFunction(function=_make_bag_recorder,
                       condition=IfCondition(record)),
    ])
