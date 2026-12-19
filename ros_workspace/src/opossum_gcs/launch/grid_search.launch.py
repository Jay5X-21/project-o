"""Grid search for mapping: camera_bridge + child_vision + child_slam (vision.launch.py) and
grid_search. Nothing flies until:

    ros2 launch opossum_gcs grid_search.launch.py
    ros2 topic pub --once /gcs/grid_search/start std_msgs/msg/Empty

    ros2 launch opossum_gcs grid_search.launch.py vision:=false   # vision.launch.py already running

Settings: grid_search, child_slam and child_vision in config/gcs.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('opossum_gcs')
    config = LaunchConfiguration('config')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=os.path.join(share, 'config', 'gcs.yaml'),
            description='parameter file (grid_search, child_slam, child_vision sections)'),
        DeclareLaunchArgument(
            'vision', default_value='true',
            description='also run vision.launch.py: camera_bridge, child_vision, child_slam'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'vision.launch.py')),
            launch_arguments={'config': config}.items(),
            condition=IfCondition(LaunchConfiguration('vision'))),

        Node(package='opossum_gcs', executable='grid_search', name='grid_search',
             parameters=[config], output='screen', emulate_tty=True),
    ])
