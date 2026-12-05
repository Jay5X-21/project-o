"""Child visual servo test: camera bridge + child_vision + platform_servo.

    ros2 launch opossum_gcs platform_servo.launch.py

Start it with the child disarmed on the platform: it arms and takes off right
away. Ctrl-C lands the child in place.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('opossum_gcs')
    config = LaunchConfiguration('config')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=os.path.join(share, 'config', 'gcs.yaml'),
            description='parameter file for the vision and servo nodes'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'vision.launch.py')),
            launch_arguments={'config': config, 'child': 'true', 'parent': 'false'}.items()),

        Node(package='opossum_gcs', executable='platform_servo_node', name='platform_servo',
             parameters=[config], output='screen', emulate_tty=True),
    ])
