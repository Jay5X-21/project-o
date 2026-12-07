"""Child ball test: camera_bridge + child_vision + child_ball_test.

    ros2 launch opossum_gcs child_ball_test.launch.py              # watch only
    ros2 launch opossum_gcs child_ball_test.launch.py fly:=true    # search flight, started with:
    ros2 topic pub --once /gcs/child_ball_test/start std_msgs/msg/Empty

Settings: child_ball_test and child_vision in config/gcs.yaml.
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
    config_dir = os.path.join(get_package_share_directory('opossum_gcs'), 'config')
    config = LaunchConfiguration('config')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=os.path.join(config_dir, 'gcs.yaml'),
            description='parameter file (child_vision and child_ball_test sections)'),
        DeclareLaunchArgument(
            'fly', default_value='false',
            description='false: only watch and report; true: search flight once started'),
        DeclareLaunchArgument(
            'bridge', default_value='true',
            description='run camera_bridge for the child camera (false if it is already running)'),
        DeclareLaunchArgument(
            'vision', default_value='true',
            description='run child_vision (false if it is already running)'),
        DeclareLaunchArgument(
            'calibration', default_value=os.path.join(config_dir, 'childcalib.json'),
            description='intrinsics camera_bridge publishes as camera_info ("" for none)'),

        # Child camera board UDP stream -> /drone_<ID>/camera/image_raw, camera_info
        Node(package='camera_bridge', executable='camera_bridge', name='camera_bridge',
             parameters=[{'calibration_file': ParameterValue(
                 LaunchConfiguration('calibration'), value_type=str)}],
             condition=IfCondition(LaunchConfiguration('bridge')),
             output='screen'),

        Node(package='opossum_gcs', executable='vision_node', name='child_vision',
             parameters=[config], condition=IfCondition(LaunchConfiguration('vision')),
             output='screen'),

        Node(package='opossum_gcs', executable='child_ball_test', name='child_ball_test',
             parameters=[config, {'fly': ParameterValue(LaunchConfiguration('fly'), value_type=bool)}],
             output='screen', emulate_tty=True),
    ])
