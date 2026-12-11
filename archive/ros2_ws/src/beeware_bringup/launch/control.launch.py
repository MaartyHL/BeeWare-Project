"""Lance uniquement le nœud de pilotage (sans lien MAVLink ni vision).

  ros2 launch beeware_bringup control.launch.py
  ros2 launch beeware_bringup control.launch.py bench_mode:=false mode:=hold
  ros2 launch beeware_bringup control.launch.py bench_mode:=false mode:=auto
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bench_mode = LaunchConfiguration('bench_mode')
    mode = LaunchConfiguration('mode')
    pilot_style = LaunchConfiguration('pilot_style')
    control_params = PathJoinSubstitution(
        [FindPackageShare('beeware_control'), 'config', 'control.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('bench_mode', default_value='true'),
        DeclareLaunchArgument('mode', default_value='manual',
                              description='manual | hold | auto (ArUco) | off'),
        DeclareLaunchArgument('pilot_style', default_value='stabilise'),
        Node(package='beeware_control', executable='flight_controller_node',
             name='flight_controller_node', output='screen',
             parameters=[control_params,
                         {'bench_mode': bench_mode, 'mode': mode,
                          'pilot_style': pilot_style}]),
    ])
