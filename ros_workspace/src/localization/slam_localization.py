"""
Project Opossum - SLAM Localization

Receives the child drone's estimated position from Eric's slam_node.py
and compares it with the flight controller's reported position. 
(Both positions are received in the local NEU coordinate frame & uses frame_utils.py to convert positions to ROS ENU coordinates.)

Monitors SLAM tracking and checks whether localization data is recent.
This node is for localization monitoring, not direct flight control.
"""

import time
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Vector3
from std_msgs.msg import String

from ros_workspace.src.localization.frame_utils import neu_to_enu, position_error, distance_3d


class SlamLocalization(Node):

    def __init__(self):
        super().__init__('slam_localization')

        # Match the drone assignment in gcs.yaml.
        self.declare_parameter('drone_id', 1)
        self.drone_id = self.get_parameter('drone_id').value

        self.slam_position = None
        self.px4_position = None
        self.slam_state = 'unknown'

        self.slam_seen = 0.0
        self.px4_seen = 0.0

        # Receive SLAM position and tracking status from slam_node.py.
        self.create_subscription(PoseStamped, f'/gcs/vision/drone_{self.drone_id}/slam/pose', self.on_slam_pose, 10)
        self.create_subscription(String, f'/gcs/vision/drone_{self.drone_id}/slam/state', self.on_slam_state, 10)

        # Receive the flight controller's reported position.
        self.create_subscription(Vector3, f'/drone_{self.drone_id}/position', self.on_px4_position, qos_profile_sensor_data)

        # Publish localization diagnostics.
        self.status_pub = self.create_publisher(String, f'/gcs/localization/drone_{self.drone_id}/status', 10)

        self.create_timer(1.0, self.update_localization)

        self.get_logger().info('SLAM localization initialized')

    # Receive the estimated SLAM position.
    def on_slam_pose(self, msg):

        expected_frame = f'drone_{self.drone_id}/local'

        if msg.header.frame_id != expected_frame:
            self.get_logger().warning('Unexpected SLAM coordinate frame')
            return

        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z

        if not self.valid_position(x, y, z):
            return

        self.slam_position = neu_to_enu(x, y, z)
        self.slam_seen = time.monotonic()

    # Receive the SLAM tracking state.
    def on_slam_state(self, msg):
        self.slam_state = msg.data.strip().lower()

    # Receive the flight controller position.
    def on_px4_position(self, msg):

        if not self.valid_position(msg.x, msg.y, msg.z):
            return

        self.px4_position = neu_to_enu(msg.x, msg.y, msg.z)
        self.px4_seen = time.monotonic()

    # Check that the received coordinates are valid.
    def valid_position(self, x, y, z):
        if not math.isfinite(x):
            return False

        if not math.isfinite(y):
            return False

        if not math.isfinite(z):
            return False

        return True

    # Check whether position data was recently received.
    def fresh(self, timestamp):
        if timestamp == 0.0:
            return False

        if time.monotonic() - timestamp > 1.0:
            return False

        return True

    # Publish the current localization status.
    def publish_status(self, status):
        msg = String()
        msg.data = status

        self.status_pub.publish(msg)

    # Compare SLAM and flight controller positions.
    def update_localization(self):

        if self.slam_state == 'lost':
            self.publish_status('slam_lost')
            return

        if self.slam_state == 'waiting':
            self.publish_status('waiting_for_slam')
            return

        if self.slam_position is None or self.px4_position is None:
            self.publish_status('waiting_for_position')
            return

        if not self.fresh(self.slam_seen):
            self.publish_status('slam_stale')
            return

        if not self.fresh(self.px4_seen):
            self.publish_status('px4_stale')
            return

        # Calculate position differences in ENU coordinates.
        dx, dy, dz = position_error(self.slam_position, self.px4_position)

        distance = distance_3d(self.slam_position, self.px4_position)

        self.publish_status('position_available')

        self.get_logger().info(f'SLAM position (ENU): {self.slam_position}')
        self.get_logger().info(f'PX4 position (ENU): {self.px4_position}')
        self.get_logger().info(f'Position difference: x={dx:.3f}, y={dy:.3f}, z={dz:.3f}')
        self.get_logger().info(f'Total position difference: {distance:.3f} m')


# Initialize ROS 2 and run the localization node.
def main():
    rclpy.init()

    node = SlamLocalization()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()