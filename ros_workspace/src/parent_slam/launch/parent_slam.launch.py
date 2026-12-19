"""Ground SLAM and a mosaic per flight on the parent's Jetson (see parent_slam/node.py).

    ros2 launch parent_slam parent_slam.launch.py
    ros2 launch parent_slam parent_slam.launch.py config:=/path/to/my.yaml

Needs MAVROS and the RealSense driver already running (topics in config/parent_slam.yaml).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('parent_slam'), 'config', 'parent_slam.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config, description='parent_slam parameter file'),
        Node(package='parent_slam', executable='parent_slam', name='parent_slam',
             parameters=[LaunchConfiguration('config')], output='screen'),
    ])
