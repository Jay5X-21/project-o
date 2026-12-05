"""Everything vision on the GCS: the camera board's UDP bridge, the ArUco
vision nodes and the child's ground SLAM (configured from gcs.yaml), and the
map -> drone_1/local transform RViz needs.

    ros2 launch opossum_gcs vision.launch.py
    ros2 launch opossum_gcs vision.launch.py parent:=true     # also the parent's RealSense
    ros2 launch opossum_gcs vision.launch.py slam:=false      # without the child's ground SLAM
    ros2 launch opossum_gcs vision.launch.py config:=/path/to/my.yaml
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
            description='parameter file for the vision nodes'),
        DeclareLaunchArgument(
            'calibration', default_value=os.path.join(config_dir, 'childcalib.json'),
            description='intrinsics camera_bridge publishes as camera_info ("" for none)'),
        DeclareLaunchArgument(
            'child', default_value='true', description='run child_vision'),
        DeclareLaunchArgument(
            'parent', default_value='false',
            description='run parent_vision (needs the Jetson streaming the RealSense)'),
        DeclareLaunchArgument(
            'slam', default_value='true', description='run child_slam (ground SLAM on the child camera)'),

        # Camera board UDP stream -> /drone_<ID>/camera/image_raw[/compressed], camera_info
        Node(package='camera_bridge', executable='camera_bridge', name='camera_bridge',
             parameters=[{'calibration_file': ParameterValue(
                 LaunchConfiguration('calibration'), value_type=str)}],
             output='screen'),

        Node(package='opossum_gcs', executable='vision_node', name='child_vision',
             parameters=[config], condition=IfCondition(LaunchConfiguration('child')),
             output='screen'),
        Node(package='opossum_gcs', executable='vision_node', name='parent_vision',
             parameters=[config], condition=IfCondition(LaunchConfiguration('parent')),
             output='screen'),
        Node(package='opossum_gcs', executable='slam_node', name='child_slam',
             parameters=[config], condition=IfCondition(LaunchConfiguration('slam')),
             output='screen'),

        # RViz: drone_1's local frame is "map" (drone_pose_visualizer publishes
        # /drone_pose there), so the vision poses in drone_1/local line up with it.
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_to_drone_1_local',
             arguments=['--frame-id', 'map', '--child-frame-id', 'drone_1/local'],
             output='screen'),
    ])
