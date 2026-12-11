"""Lance la vision : pont UDP->ROS + détecteur ArUco (Python système).

  ros2 launch beeware_bringup vision.launch.py
  ros2 launch beeware_bringup vision.launch.py start_detector:=false  # pont seul
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

DEFAULT_VISION_SCRIPT = ('/home/martin/BeeWare-Project/ros2_ws/src/'
                         'beeware_vision/beeware_vision/aruco_detector.py')


def generate_launch_description():
    start_detector = LaunchConfiguration('start_detector')
    vision_script = LaunchConfiguration('vision_script')

    from launch_ros.actions import Node
    bridge = Node(package='beeware_vision', executable='vision_bridge_node',
                  name='vision_bridge_node', output='screen')
    detector = ExecuteProcess(
        cmd=['env', '-u', 'PYTHONPATH', '-u', 'LD_LIBRARY_PATH',
             '/usr/bin/python3', vision_script],
        output='screen',
        condition=IfCondition(start_detector),
    )
    return LaunchDescription([
        DeclareLaunchArgument('start_detector', default_value='true'),
        DeclareLaunchArgument('vision_script', default_value=DEFAULT_VISION_SCRIPT),
        bridge,
        detector,
    ])
