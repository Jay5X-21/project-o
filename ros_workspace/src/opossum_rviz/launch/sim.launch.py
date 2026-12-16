"""Simulated ball-search mission in RViz: no drones needed.

    ros2 launch opossum_rviz sim.launch.py

Runs the simulator (fake child firmware + fake MAVROS parent + ball), the real
coordinator, viz_node and RViz with the Opossum panel. Press START MISSION in the
panel (or: ros2 action send_goal /coordinator/mission opossum_interfaces/action/Mission
"{child_id: 1}"), RESET SIM to put both drones back, NEW BALL to move the ball.

    ros2 launch opossum_rviz sim.launch.py ball:='[4.0, -3.0]'    # ball forward, right (m)
    ros2 launch opossum_rviz sim.launch.py ball:='[20.0, 0.0]'    # outside the field: nothing found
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
    gcs_config = os.path.join(get_package_share_directory('opossum_gcs'), 'config', 'gcs.yaml')
    rviz_config = os.path.join(get_package_share_directory('opossum_rviz'), 'rviz', 'opossum.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('ball', default_value='[9.0, 3.6]',
                              description='ball position [forward, right] in m from the start'),
        DeclareLaunchArgument('heading_deg', default_value='25.0',
                              description='direction the drones face, clockwise from North'),
        DeclareLaunchArgument('rviz', default_value='true', description='start RViz'),

        Node(package='opossum_gcs', executable='sim_node', name='sim', output='screen',
             parameters=[{
                 # No value_type: the argument text is read as YAML (a list, a float).
                 'ball': ParameterValue(LaunchConfiguration('ball')),
                 'heading_deg': ParameterValue(LaunchConfiguration('heading_deg')),
             }]),
        # The sim's MAVROS is under /mavros; on the Jetson it is at the root (gcs.yaml: '').
        Node(package='opossum_gcs', executable='coordinator', name='coordinator', output='screen',
             parameters=[gcs_config, {'parent_mavros': '/mavros'}]),
        Node(package='opossum_gcs', executable='viz_node', name='viz', output='screen',
             parameters=[gcs_config]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', rviz_config], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
