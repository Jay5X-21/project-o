#!/usr/bin/env python3

"""
Project Opossum - Cooperative Search and Recovery Mission

The parent and child start together and search in opposite directions.

If the parent finds the target, the child travels toward the parent.
If the child finds the target, the parent travels toward the child.

The finder reports the target location and holds its position.

Manhattan controllers handle movement.
Vision nodes handle target detection.
Localization handles transformations between drone frames.
The docking controller handles final alignment and landing.
Coordinator for management of the overall mission phases and drone roles.


Coordinates:
    X = North
    Y = East
    Z = Up

Left-handed NEU coordinate not a standard right-handed ROS/PX4 coordinate frame.
PX4 uses NED, while standard ROS uses ENU.
Use frame_utils.py when converting.
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String, Bool, Empty
from geometry_msgs.msg import PoseStamped, Vector3


# Mission configuration
PARENT = 'drone_2'  # TODO: Confirm final parent ID
CHILD = 'drone_1'   # TODO: Confirm final child ID

SEARCH_DISTANCE = 1.0
SEARCH_TIMEOUT = 60.0
RENDEZVOUS_TIMEOUT = 60.0
POSITION_TOLERANCE = 0.10
TELEMETRY_TIMEOUT = 1.0


class OpossumMission(Node):

    def __init__(self):
        super().__init__('opossum_mission')

        self.phase = 'WAITING'
        self.phase_start = time.monotonic()

        self.position = {PARENT: None, CHILD: None}
        self.position_time = {PARENT: 0.0, CHILD: 0.0}

        self.state = {PARENT: 'unknown', CHILD: 'unknown'}
        self.state_time = {PARENT: 0.0, CHILD: 0.0}

        self.goal = {PARENT: None, CHILD: None}

        self.finder = None
        self.mover = None
        self.target = None
        self.rendezvous_goal = None

        self.start_requested = False
        self.safety_ready = False
        self.safety_time = 0.0

        # Manhattan movement publishers
        self.goal_pub = {}

        for drone in (PARENT, CHILD):
            self.goal_pub[drone] = self.create_publisher(PoseStamped, f'/gcs/{drone}/manhattan_goal', 10)

        # Receive drone positions and states
        self.create_subscription(Vector3, f'/{PARENT}/position', self.parent_position_callback, qos_profile_sensor_data)
        self.create_subscription(Vector3, f'/{CHILD}/position', self.child_position_callback, qos_profile_sensor_data)

        self.create_subscription(String, f'/{PARENT}/state', self.parent_state_callback, 10)
        self.create_subscription(String, f'/{CHILD}/state', self.child_state_callback, 10)

        # Receive target detection from Eric's vision_node.py
        self.create_subscription(PoseStamped, f'/gcs/vision/{PARENT}/target', self.parent_target_callback, 10)
        self.create_subscription(PoseStamped, f'/gcs/vision/{CHILD}/target', self.child_target_callback, 10)

        # Mission start interface documented in gcs.yaml
        self.create_subscription(Empty, '/gcs/mission/start', self.start_callback, 10)

        # TODO: Connect coordinator readiness and collision monitoring
        self.create_subscription(Bool, '/TODO/mission/safety_ready', self.safety_callback, 10)

        # TODO: Receive a safe approach goal from localization
        self.create_subscription(PoseStamped, '/TODO/localization/rendezvous_goal', self.rendezvous_callback, 10)

        # Publish mission information
        self.status_pub = self.create_publisher(String, '/gcs/mission/status', 10)
        self.finder_pub = self.create_publisher(String, '/gcs/mission/finder', 10)
        self.target_pub = self.create_publisher(PoseStamped, '/gcs/mission/target', 10)
        self.reference_pub = self.create_publisher(PoseStamped, '/gcs/mission/rendezvous_reference', 10)

        # TODO: Connect docking and abort interfaces
        self.docking_pub = self.create_publisher(String, '/TODO/docking/command', 10)
        self.abort_pub = self.create_publisher(String, '/TODO/mission/abort_request', 10)

        self.timer = self.create_timer(0.1, self.run_mission)

    # Receive drone positions
    def parent_position_callback(self, msg):
        self.position[PARENT] = (msg.x, msg.y, msg.z)
        self.position_time[PARENT] = time.monotonic()

    def child_position_callback(self, msg):
        self.position[CHILD] = (msg.x, msg.y, msg.z)
        self.position_time[CHILD] = time.monotonic()

    # Receive drone states
    def parent_state_callback(self, msg):
        self.state[PARENT] = msg.data.strip().lower()
        self.state_time[PARENT] = time.monotonic()

    def child_state_callback(self, msg):
        self.state[CHILD] = msg.data.strip().lower()
        self.state_time[CHILD] = time.monotonic()

    def start_callback(self, msg):
        self.start_requested = True

    def safety_callback(self, msg):
        self.safety_ready = msg.data
        self.safety_time = time.monotonic()

    # Receive target detection
    def parent_target_callback(self, msg):
        self.target_found(PARENT, msg)

    def child_target_callback(self, msg):
        self.target_found(CHILD, msg)

    # Determine which drone found the target first
    def target_found(self, drone, msg):
        if self.phase != 'SEARCHING':
            return

        if self.finder is not None:
            return

        if msg.header.frame_id != f'{drone}/local':
            return

        if not self.valid_position(msg.pose.position.x, msg.pose.position.y, msg.pose.position.z):
            return

        self.finder = drone
        self.target = msg

        if drone == PARENT:
            self.mover = CHILD
        else:
            self.mover = PARENT

        self.get_logger().info(f'{drone} found the target')

    # Receive the rendezvous goal in the moving drone's local frame
    def rendezvous_callback(self, msg):
        if self.phase != 'WAITING_FOR_RENDEZVOUS':
            return

        if msg.header.frame_id != f'{self.mover}/local':
            return

        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z

        if not self.valid_position(x, y, z):
            return

        self.rendezvous_goal = (x, y, z)

    def valid_position(self, x, y, z):
        if not math.isfinite(x):
            return False

        if not math.isfinite(y):
            return False

        if not math.isfinite(z):
            return False

        return True

    # Create a position message
    def create_pose(self, x, y, z, frame):
        msg = PoseStamped()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame

        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)

        msg.pose.orientation.w = 1.0

        return msg

    # Send a goal to the Manhattan controller
    def send_goal(self, drone, x, y, z):
        msg = self.create_pose(x, y, z, 'px4_local_ned')

        self.goal[drone] = (x, y, z)
        self.goal_pub[drone].publish(msg)

        self.get_logger().info(f'{drone} goal: {x}, {y}, {z}')

    # Hold the current position
    def hold_position(self, drone):
        x, y, z = self.position[drone]

        self.send_goal(drone, x, y, z)

    # Check both drones are ready for movement
    def drones_ready(self):
        if not self.safety_ready:
            return False

        if time.monotonic() - self.safety_time > TELEMETRY_TIMEOUT:
            return False

        for drone in (PARENT, CHILD):

            if self.state[drone] != 'mission':
                return False

            if self.position[drone] is None:
                return False

            if time.monotonic() - self.position_time[drone] > TELEMETRY_TIMEOUT:
                return False

            if time.monotonic() - self.state_time[drone] > TELEMETRY_TIMEOUT:
                return False

            x, y, z = self.position[drone]

            if not self.valid_position(x, y, z):
                return False

        return True

    # Check whether a drone has arrived at its goal
    def arrived(self, drone):
        if self.goal[drone] is None:
            return False

        current = self.position[drone]
        goal = self.goal[drone]

        for i in range(3):
            if abs(current[i] - goal[i]) > POSITION_TOLERANCE:
                return False

        return True

    # Update the mission phase
    def set_phase(self, phase):
        self.phase = phase
        self.phase_start = time.monotonic()

        msg = String()
        msg.data = phase

        self.status_pub.publish(msg)
        self.get_logger().info(f'Mission phase: {phase}')

    # Send the drones in opposite directions
    def start_search(self):
        parent_x, parent_y, parent_z = self.position[PARENT]
        child_x, child_y, child_z = self.position[CHILD]

        # Parent moves right, child moves left
        self.send_goal(PARENT, parent_x, parent_y + SEARCH_DISTANCE, parent_z)
        self.send_goal(CHILD, child_x, child_y - SEARCH_DISTANCE, child_z)

        self.set_phase('SEARCHING')

    # Report the target location and stop searching
    def report_target(self):
        msg = String()
        msg.data = self.finder

        self.finder_pub.publish(msg)
        self.target_pub.publish(self.target)

        self.hold_position(PARENT)
        self.hold_position(CHILD)

        self.set_phase('HOLDING')

    # Request the location of the stationary drone
    def request_rendezvous(self):
        x, y, z = self.position[self.finder]

        msg = self.create_pose(x, y, z, f'{self.finder}/local')

        self.rendezvous_goal = None

        self.set_phase('WAITING_FOR_RENDEZVOUS')

        self.reference_pub.publish(msg)

    # Move the other drone toward a safe approach point
    def start_rendezvous(self):
        x, y, z = self.rendezvous_goal

        self.send_goal(self.mover, x, y, z)

        self.set_phase('RENDEZVOUS')

    # Request the final docking handoff
    def begin_docking(self):
        msg = String()

        # TODO: Confirm docking handoff and Manhattan control release
        msg.data = 'TODO_START_DOCKING'

        self.docking_pub.publish(msg)

        self.set_phase('RENDEZVOUS_COMPLETE')

    # Report mission failure
    def stop_mission(self, reason):
        self.set_phase('STOPPED')

        msg = String()
        msg.data = reason

        self.abort_pub.publish(msg)

        self.get_logger().error(reason)

    # Execute the cooperative mission
    def run_mission(self):

        if self.phase == 'STOPPED':
            return

        if self.phase == 'RENDEZVOUS_COMPLETE':
            return

        if self.phase == 'WAITING':

            if self.start_requested and self.drones_ready():
                self.start_search()

            return

        if not self.drones_ready():
            self.stop_mission('Drone readiness lost')
            return

        # Search until either drone finds the target
        if self.phase == 'SEARCHING':

            if self.finder is not None:
                self.report_target()

            elif time.monotonic() - self.phase_start > SEARCH_TIMEOUT:
                self.stop_mission('Target not found')

        # Wait for both drones to hold their positions
        elif self.phase == 'HOLDING':

            if self.arrived(PARENT) and self.arrived(CHILD):
                self.request_rendezvous()

            elif time.monotonic() - self.phase_start > RENDEZVOUS_TIMEOUT:
                self.stop_mission('Holding timeout')

        # Wait for the transformed approach goal
        elif self.phase == 'WAITING_FOR_RENDEZVOUS':

            if self.rendezvous_goal is not None:
                self.start_rendezvous()

            elif time.monotonic() - self.phase_start > RENDEZVOUS_TIMEOUT:
                self.stop_mission('Localization timeout')

        # Move the other drone toward the finder
        elif self.phase == 'RENDEZVOUS':

            if self.arrived(self.mover) and self.arrived(self.finder):
                self.begin_docking()

            elif time.monotonic() - self.phase_start > RENDEZVOUS_TIMEOUT:
                self.stop_mission('Rendezvous timeout')


def main():
    rclpy.init()

    node = OpossumMission()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()