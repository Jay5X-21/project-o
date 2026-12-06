"""GCS view: viz_node (telemetry -> markers) + RViz with the Opossum panel.

    ros2 launch opossum_rviz rviz.launch.py

Run it next to the vision and servo launches:
    ros2 launch opossum_gcs vision.launch.py
    ros2 launch opossum_gcs platform_servo.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gcs_config = os.path.join(get_package_share_directory('opossum_gcs'), 'config', 'gcs.yaml')
    rviz_config = os.path.join(get_package_share_directory('opossum_rviz'), 'rviz', 'opossum.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=gcs_config,
                              description='parameter file with the viz block'),
        DeclareLaunchArgument('rviz_config', default_value=rviz_config,
                              description='RViz layout'),

        Node(package='opossum_gcs', executable='viz_node', name='viz',
             parameters=[LaunchConfiguration('config')], output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', LaunchConfiguration('rviz_config')], output='screen'),
    ])
