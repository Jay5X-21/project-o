"""Ball-search coordinator with its parameters from config/gcs.yaml (coordinator section).

    ros2 launch opossum_gcs coordinator.launch.py
    ros2 launch opossum_gcs coordinator.launch.py config:=/path/to/my.yaml

Then START MISSION in the RViz panel, or:
    ros2 action send_goal /coordinator/mission opossum_interfaces/action/Mission "{child_id: 1}" --feedback
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('opossum_gcs'), 'config', 'gcs.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config,
                              description='parameter file with the coordinator section'),
        Node(package='opossum_gcs', executable='coordinator', name='coordinator',
             parameters=[LaunchConfiguration('config')], output='screen'),
    ])
