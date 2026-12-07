#!/usr/bin/env python3
"""
Manhattan distance controller node for the child drone.

Takes a goal on /gcs/<drone>/manhattan_goal (x north, y east, z up, meters) and flies there
one axis at a time by sending setpoints to /gcs/<drone>/control.
Status goes out on /gcs/<drone>/manhattan_status, distance left on /gcs/<drone>/manhattan_distance.

    ros2 run reciever manhattan_controller
    ros2 topic pub --once /gcs/drone_1/manhattan_goal geometry_msgs/msg/PoseStamped \
      "{pose: {position: {x: 1.0, y: 0.5, z: 1.2}}}"

See the README for all the parameters.
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String, Float32
from geometry_msgs.msg import PoseStamped, Vector3

try:
    from reciever.manhattan_logic import ManhattanController
except ImportError:  # running the file directly
    from manhattan_logic import ManhattanController


class ManhattanControllerNode(Node):

    def __init__(self):
        super().__init__('manhattan_controller')

        self.declare_parameter('drone_name', 'drone_1')
        self.declare_parameter('tolerance', 0.10)          # m, per axis
        self.declare_parameter('lookahead', 0.50)          # m, max carrot distance
        self.declare_parameter('axis_order', 'auto')       # 'auto' or e.g. 'xyz'
        self.declare_parameter('rate', 20.0)               # Hz
        self.declare_parameter('yaw', 0.0)                 # rad, 0 = north
        self.declare_parameter('position_timeout', 0.5)    # s
        self.declare_parameter('require_mission_state', True)
        # firmware spends ~6.5 s arming + climbing to 1.5 m after entering mission
        # and ignores setpoints until then, so wait before planning the route
        self.declare_parameter('mission_start_delay', 7.0)  # s
        # optional goal at launch, NaN means no goal
        self.declare_parameter('goal_x', float('nan'))
        self.declare_parameter('goal_y', float('nan'))
        self.declare_parameter('goal_z', float('nan'))

        p = lambda name: self.get_parameter(name).value
        drone = p('drone_name')
        self.yaw = float(p('yaw'))
        self.position_timeout = float(p('position_timeout'))
        self.require_mission = bool(p('require_mission_state'))
        self.mission_start_delay = float(p('mission_start_delay'))
        self.mission_start_time = None   # monotonic time we saw the drone enter mission

        self.ctrl = ManhattanController(
            tolerance=float(p('tolerance')),
            lookahead=float(p('lookahead')),
            axis_order=str(p('axis_order')),
        )

        self.position = None
        self.position_time = None
        self.state = 'unknown'
        self.pending_goal = None     # goal waiting for a fresh position/mission
        self.last_status = None

        launch_goal = (p('goal_x'), p('goal_y'), p('goal_z'))
        if all(math.isfinite(v) for v in launch_goal):
            self.pending_goal = tuple(float(v) for v in launch_goal)

        # best effort so it works with whatever QoS the firmware publishes with
        self.create_subscription(Vector3, f'/{drone}/position',
                                 self.position_callback, qos_profile_sensor_data)
        self.create_subscription(String, f'/{drone}/state',
                                 self.state_callback, 10)
        self.create_subscription(PoseStamped, f'/gcs/{drone}/manhattan_goal',
                                 self.goal_callback, 10)

        self.control_pub = self.create_publisher(
            PoseStamped, f'/gcs/{drone}/control', 10)
        self.status_pub = self.create_publisher(
            String, f'/gcs/{drone}/manhattan_status', 10)
        self.distance_pub = self.create_publisher(
            Float32, f'/gcs/{drone}/manhattan_distance', 10)

        self.timer = self.create_timer(1.0 / float(p('rate')), self.tick)

        self.get_logger().info(
            f'Manhattan controller for {drone}: tolerance={self.ctrl.tolerance} m, '
            f'lookahead={self.ctrl.lookahead} m, axis_order={self.ctrl.axis_order}')

    def position_callback(self, msg):
        self.position = (msg.x, msg.y, msg.z)
        self.position_time = time.monotonic()

    def state_callback(self, msg):
        new_state = msg.data.strip()
        if new_state != self.state:
            # firmware wipes setpoints on mission start: restart the goal from where we are now
            if new_state == 'mission' and self.ctrl.has_goal:
                self.pending_goal = self.ctrl.goal
                self.ctrl.clear()
            if new_state == 'mission':
                if self.state == 'unknown':
                    # node started while the drone was already flying: no takeoff to wait for
                    self.mission_start_time = float('-inf')
                    self.get_logger().info('Drone already in mission, skipping takeoff wait')
                else:
                    self.mission_start_time = time.monotonic()
            else:
                self.mission_start_time = None
            self.state = new_state

    def goal_callback(self, msg):
        goal = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)
        if not all(math.isfinite(v) for v in goal):
            self.get_logger().error(f'Ignoring non-finite goal {goal}')
            return
        self.get_logger().info(
            f'New goal: x={goal[0]:.2f} y={goal[1]:.2f} z={goal[2]:.2f}')
        self.ctrl.clear()
        self.pending_goal = goal

    def position_fresh(self):
        return (self.position_time is not None and
                time.monotonic() - self.position_time <= self.position_timeout)

    def tick(self):
        if not self.ctrl.has_goal and self.pending_goal is None:
            self.set_status('idle')
            return

        # don't send anything unless the drone is actually flying a mission
        if self.require_mission and self.state != 'mission':
            self.set_status('waiting_for_mission')
            return

        # firmware is still arming/climbing and ignores setpoints: plan from where it ends up
        if (self.require_mission and self.mission_start_time is not None and
                time.monotonic() - self.mission_start_time < self.mission_start_delay):
            self.set_status('waiting_for_takeoff')
            return

        # old position data: stop sending, the drone just holds the last setpoint
        if not self.position_fresh():
            self.set_status('stale_position')
            return

        if self.pending_goal is not None:
            self.ctrl.set_goal(self.pending_goal, self.position)
            self.get_logger().info(
                f"Axis order: {' -> '.join(self.ctrl.order)}")
            self.pending_goal = None

        setpoint = self.ctrl.update(self.position)
        self.send_setpoint(setpoint)

        dist = Float32()
        dist.data = float(self.ctrl.distance_remaining(self.position))
        self.distance_pub.publish(dist)

        axis = self.ctrl.active_axis
        if axis is not None:
            self.set_status(f'moving_{axis}')
        elif self.ctrl.arrived(self.position):
            self.set_status('arrived')
        else:
            self.set_status('settling')

    def send_setpoint(self, sp):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'px4_local_ned'
        msg.pose.position.x = float(sp[0])
        msg.pose.position.y = float(sp[1])
        msg.pose.position.z = float(sp[2])
        # yaw only quaternion, the firmware pulls yaw back out with atan2
        msg.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.orientation.w = math.cos(self.yaw / 2.0)
        self.control_pub.publish(msg)

    def set_status(self, status):
        # only log when the status changes so it doesn't spam
        if status != self.last_status:
            self.get_logger().info(f'Status: {status}')
            self.last_status = status
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ManhattanControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
