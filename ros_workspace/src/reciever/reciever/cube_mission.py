#!/usr/bin/env python3
"""Hover test: take off, hover HOVER_HEIGHT above the launch point for
HOVER_TIME seconds, then land in place.

The firmware's takeoff always climbs toward its own MISSION_TAKEOFF_ALT_M
(1.5 m) for ~6.5 s before it follows GCS setpoints, so the drone goes up
first and then settles down to HOVER_HEIGHT.
"""

import signal
import time
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, Vector3


# MISSION CONFIGURATION
# Positions are PX4 local coordinates: X = North, Y = East (meters),
# Z positive UP (px4 has the opposite). The hover point is relative to
# wherever the drone is when the script starts.

HOVER_HEIGHT = 0.5      # m above the launch point
HOVER_TIME = 5.0        # s, counted from when the drone reaches HOVER_HEIGHT
REACH_TOLERANCE = 0.1   # m, how close in height counts as reached
REACH_TIMEOUT = 15.0    # s, land anyway if HOVER_HEIGHT isn't reached by then

POSITION_TIMEOUT = 5.0  # s to wait for /drone_1/position before giving up
TAKEOFF_WAIT = 6.0
PUBLISH_RATE = 10.0


class HoverMission(Node):

    def __init__(self):
        super().__init__('hover_mission')

        self.command_pub = self.create_publisher(
            String,
            '/gcs/drone_1/command',
            10
        )

        self.control_pub = self.create_publisher(
            PoseStamped,
            '/gcs/drone_1/control',
            10
        )

        self.state = 'unknown'
        self.position = None

        self.state_sub = self.create_subscription(
            String,
            '/drone_1/state',
            self.state_callback,
            10
        )

        self.position_sub = self.create_subscription(
            Vector3,
            '/drone_1/position',
            self.position_callback,
            10
        )

    def state_callback(self, msg):
        self.state = msg.data

    def position_callback(self, msg):
        self.position = (msg.x, msg.y, msg.z)

    def send_command(self, command):
        msg = String()
        msg.data = command
        self.command_pub.publish(msg)
        self.get_logger().info(f'Sent command: {command}')

    def disarm(self):
        self.get_logger().warning('Ctrl-C: sending COMMAND_DISARM')
        msg = String()
        msg.data = 'COMMAND_DISARM'
        # Repeat it: the process exits right after, and a single message can
        # be dropped before it reaches the drone.
        for _ in range(3):
            self.command_pub.publish(msg)
            time.sleep(0.1)

    def send_position(self, x, y, z):
        msg = PoseStamped()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'px4_local_ned'

        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)

        # Identity quaternion: yaw = 0
        msg.pose.orientation.x = 0.0
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = 0.0
        msg.pose.orientation.w = 1.0

        self.control_pub.publish(msg)

    def wait_for(self, condition, timeout):
        start = time.monotonic()

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

            if condition():
                return True

            if time.monotonic() - start > timeout:
                return False

        return False

    def hold(self, target, duration, until=lambda: False, check_state=True):
        """Stream target for up to duration seconds. Returns True as soon as
        until() is true; returns False on timeout or if the drone leaves the
        mission state."""
        end = time.monotonic() + duration

        while rclpy.ok() and time.monotonic() < end:
            if check_state and self.state != 'mission':
                return False
            if until():
                return True

            self.send_position(*target)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(1.0 / PUBLISH_RATE)

        return False

    def left_mission(self):
        if self.state != 'mission':
            self.get_logger().error(f'Drone left mission state: {self.state}')
            return True
        return False

    def run_mission(self):
        # Give ROS time to connect, and get the launch point.
        self.get_logger().info('Waiting for ROS connections and drone position...')
        self.wait_for(lambda: False, 2.0)
        if not self.wait_for(lambda: self.position is not None, POSITION_TIMEOUT):
            self.get_logger().error(
                'No /drone_1/position received. Mission aborted.')
            return

        home_x, home_y, home_z = self.position
        target = (home_x, home_y, home_z + HOVER_HEIGHT)
        self.get_logger().info(
            f'Launch point N={home_x:.2f} E={home_y:.2f} U={home_z:.2f}; '
            f'hover target U={target[2]:.2f}')

        # 1. ARM / prepare PX4
        self.send_command('COMMAND_ARM')
        self.get_logger().info('Waiting for state: armed')
        if not self.wait_for(lambda: self.state == 'armed', 10.0):
            self.get_logger().error('ARM timeout. Mission aborted.')
            return

        # 2. Take off. The firmware climbs on its own first; stream the hover
        # setpoint the whole time so it's used as soon as the firmware hands over.
        self.send_command('COMMAND_MISSION_START')
        self.get_logger().info('Taking off...')
        self.hold(target, TAKEOFF_WAIT, check_state=False)
        if self.left_mission():
            return

        # 3. Settle at the hover height.
        self.get_logger().info(f'Moving to {HOVER_HEIGHT:.2f} m above launch')
        reached = self.hold(
            target, REACH_TIMEOUT,
            until=lambda: abs(self.position[2] - target[2]) < REACH_TOLERANCE)
        if self.left_mission():
            return

        # 4. Hover.
        if reached:
            self.get_logger().info(f'Hovering for {HOVER_TIME:.1f} s')
            self.hold(target, HOVER_TIME)
            if self.left_mission():
                return
        else:
            self.get_logger().warning(
                f'Did not reach {HOVER_HEIGHT:.2f} m within '
                f'{REACH_TIMEOUT:.0f} s, landing')

        # 5. Land in place.
        self.get_logger().info('Landing.')
        self.send_command('COMMAND_ELAND')


def main():
    # No rclpy signal handler: it would shut down the context on Ctrl-C
    # before we get the chance to publish the disarm command.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    node = HoverMission()

    try:
        node.run_mission()
    except KeyboardInterrupt:
        # Don't let a second Ctrl-C cut the disarm short.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.disarm()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
