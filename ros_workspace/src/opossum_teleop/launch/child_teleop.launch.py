"""Fly the child by hand with an Xbox controller: joy's game_controller_node + child_teleop.

    ros2 launch opossum_teleop child_teleop.launch.py
    ros2 launch opossum_teleop child_teleop.launch.py joy:=false   # a joy driver is already running

X take off, B land, Y land on the platform (needs child_vision), A KILL.
Left stick climb / turn, right stick forward / sideways.
Settings: config/xbox.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('opossum_teleop'), 'config', 'xbox.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config, description='child_teleop parameter file'),
        DeclareLaunchArgument('joy', default_value='true',
                              description='run game_controller_node (false if a joy driver is already running)'),
        DeclareLaunchArgument('device_id', default_value='0', description='which controller, if several are connected'),

        # Xbox controller -> /joy. autorepeat_rate keeps /joy coming while the sticks are still,
        # so silence means the controller is gone.
        Node(package='joy', executable='game_controller_node', name='joy',
             parameters=[{
                 'device_id': ParameterValue(LaunchConfiguration('device_id'), value_type=int),
                 'deadzone': 0.05,
                 'autorepeat_rate': 20.0,
             }],
             condition=IfCondition(LaunchConfiguration('joy')),
             output='screen'),

        Node(package='opossum_teleop', executable='child_teleop', name='child_teleop',
             parameters=[LaunchConfiguration('config')],
             output='screen', emulate_tty=True),
    ])
