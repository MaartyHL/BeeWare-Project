"""Lance uniquement le pont MAVLink + le dashboard (toutes les données Pixhawk -> ROS 2).

  ros2 launch beeware_bringup link.launch.py
Puis inspecter :  ros2 topic echo /beeware/dashboard        # résumé temps réel (SSH)
                  ros2 topic list | grep beeware
                  ros2 topic echo /beeware/mavlink/attitude
                  ros2 topic echo /beeware/rc/channels
                  ros2 topic echo /beeware/link/status
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    link_params = PathJoinSubstitution(
        [FindPackageShare('beeware_link'), 'config', 'link.yaml'])
    return LaunchDescription([
        Node(package='beeware_link', executable='mavlink_bridge_node',
             name='mavlink_bridge_node', output='screen', parameters=[link_params]),
        Node(package='beeware_link', executable='dashboard_node',
             name='dashboard_node', output='screen'),
    ])
