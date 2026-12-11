#!/usr/bin/env python3
"""Grid search: fly the child slowly in a lawnmower over a box ahead and to the right of where
it starts (default 20 m x 20 m at 2.5 m), for mapping with child_slam.

    ros2 launch opossum_gcs grid_search.launch.py         # + camera_bridge, child_vision, child_slam
    ros2 topic pub --once /gcs/grid_search/start std_msgs/msg/Empty

Until started it only prints the plan and the child's telemetry. Once started, from where the
child sits:
    1. TAKEOFF  COMMAND_ARM, COMMAND_MISSION_START: the firmware climbs to 1.5 m on its own.
    2. SEARCH   climb to `height`, then the lanes: along forward for box[0] metres, stepping
                right lane_spacing (evenly, at most that) until box[1] metres right, then back
                to land_spot. The setpoint moves along the route at `speed`, and waits if the
                child falls more than `lookahead` behind it.
    3. LANDING  COMMAND_ELAND at land_spot.
"Forward" is the child's heading at the start, "right" 90 deg clockwise from it; with
north_up: true they are North and East instead (the box is then up and right on the mosaic).
The heading is held at the start heading all the way.

Stale telemetry, max_time running out, or Ctrl-C: E-LAND where it is. If the child leaves
mission state on its own (E-LAND / KILL from the RViz panel, a firmware failsafe, RC), this
stops commanding it. Don't run it together with child_teleop: both send /gcs/<drone>/control.

Topics (drone = drone_1)
    in:  /<drone>/state, /<drone>/position (N, E, Up), /<drone>/attitude (roll, pitch, yaw)
    out: /gcs/<drone>/command, /gcs/<drone>/control
"""

import math
import signal
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty, String

from opossum_gcs.drone_utils import MissionFrame, retry
from opossum_gcs.geometry import yaw_to_quaternion
from opossum_gcs.grid import Carrot, distance, grid_route, path_length

# Phases in which setpoints stream to a flying child.
STREAMING = ('TAKEOFF', 'SEARCH')


class GridSearch(Node):

    def __init__(self):
        super().__init__('grid_search')

        p = lambda name, default: self.declare_parameter(name, default).value
        self.drone = p('drone', 'drone_1')
        rate = p('rate', 10.0)
        self.height = p('height', 2.5)
        self.box = [float(v) for v in p('box', [20.0, 20.0])]
        self.north_up = p('north_up', False)
        self.lane_spacing = p('lane_spacing', 2.0)
        self.speed = p('speed', 0.5)
        self.lookahead = p('lookahead', 1.0)
        self.tolerance = p('waypoint_tolerance', 0.3)
        self.land_spot = [float(v) for v in p('land_spot', [1.0, 1.0])]
        self.takeoff_time = p('takeoff_time', 7.0)
        self.telemetry_timeout = p('telemetry_timeout', 1.0)
        self.max_time = p('max_time', 840.0)

        if len(self.box) != 2 or len(self.land_spot) != 2:
            raise ValueError('box is [forward, right] and land_spot [forward, right], in metres')
        if self.speed <= 0 or self.speed > 2.0:
            raise ValueError('speed must be in (0, 2] m/s')

        d = self.drone
        self.command_pub = self.create_publisher(String, f'/gcs/{d}/command', 10)
        self.control_pub = self.create_publisher(PoseStamped, f'/gcs/{d}/control', 10)
        self.create_subscription(String, f'/{d}/state', self.on_state, 10)
        self.create_subscription(Vector3, f'/{d}/position', self.on_position, qos_profile_sensor_data)
        self.create_subscription(Vector3, f'/{d}/attitude', self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(Empty, '/gcs/grid_search/start', self.on_start, 10)

        self.state = None
        self.position = None
        self.position_time = None
        self.heading = None

        self.phase = 'READY'
        self.phase_start = time.monotonic()
        self.flight_start = None
        self.frame = None           # start point and heading: (forward, right, Up) <-> local
        self.hold_heading = None    # yaw held all flight: the start heading
        self.carrot = None
        self.setpoint = None        # mission frame
        self.lanes = grid_route(self.box[0], self.box[1], self.lane_spacing, self.height)
        self.last_tick = None
        self.check = None
        self.outcome = None

        self.create_timer(1.0 / rate, self.tick)
        self.create_timer(1.0, self.report)

        n_lanes = len(self.lanes) // 2
        gap = self.box[1] / max(n_lanes - 1, 1)
        self.get_logger().warn(
            f'Grid search: {self.box[0]:.0f} m {"north" if self.north_up else "forward"} x '
            f'{self.box[1]:.0f} m {"east" if self.north_up else "right"} of the start at {self.height:.1f} m, '
            f'{n_lanes} lanes {gap:.2f} m apart, {self.speed:.2f} m/s: about '
            f'{self.planned_time() / 60:.1f} min in the air. Start with\n'
            '    ros2 topic pub --once /gcs/grid_search/start std_msgs/msg/Empty\n'
            '  RViz panel E-LAND / KILL CHILD stay live; Ctrl-C here E-LANDs.')

    # ------------------------------------------------------------------ inputs

    def on_state(self, msg):
        state = msg.data.strip().lower()
        if state != self.state:
            self.get_logger().info(f'{self.drone} state: {state}')
        self.state = state

    def on_position(self, msg):
        self.position = (msg.x, msg.y, msg.z)
        self.position_time = time.monotonic()

    def on_attitude(self, msg):
        self.heading = msg.z        # PX4 yaw: clockwise from North

    def on_start(self, _msg):
        if self.phase != 'READY':
            self.get_logger().warn(f'Start ignored: already {self.phase}')
            return
        problem = self.start_problem()
        if problem:
            self.get_logger().error(f'Not starting: {problem}')
            return
        n, e, _ = self.position
        self.frame = MissionFrame((n, e, 0.0), 0.0 if self.north_up else self.heading)   # z stays absolute Up
        self.hold_heading = self.heading
        self.flight_start = time.monotonic()
        self.check = retry(lambda: self.send('COMMAND_ARM'), lambda: self.state in ('armed', 'mission'))
        self.set_phase('ARMING')

    # ----------------------------------------------------------------- helpers

    def route_after_takeoff(self, start_height):
        """Climb over the start, the lanes, then land_spot: what the carrot follows."""
        land = (self.land_spot[0], self.land_spot[1], self.height)
        return [(0.0, 0.0, self.height)] + self.lanes + [land], (0.0, 0.0, start_height)

    def planned_time(self):
        route, start = self.route_after_takeoff(1.5)
        return self.takeoff_time + path_length([start] + route) / self.speed

    def fresh(self):
        return self.position_time is not None and time.monotonic() - self.position_time <= self.telemetry_timeout

    def start_problem(self):
        if self.position is None or self.heading is None:
            return f'no telemetry on /{self.drone}/position and /attitude'
        if not self.fresh():
            return 'telemetry is stale'
        if self.state not in ('disarmed', 'armed'):
            return f'{self.drone} is {self.state}, not disarmed'
        if self.planned_time() > self.max_time:
            return (f'the plan takes {self.planned_time() / 60:.1f} min, over max_time '
                    f'({self.max_time / 60:.1f} min): raise speed or lane_spacing, or shrink box')
        return None

    def send(self, command):
        self.command_pub.publish(String(data=command))
        self.get_logger().info(f'Sent {command}')

    def set_phase(self, phase):
        self.phase = phase
        self.phase_start = time.monotonic()
        self.get_logger().info(f'--- {phase}')

    def elapsed(self):
        return time.monotonic() - self.phase_start

    def here(self):
        """The child's position in the mission frame."""
        return self.frame.to_mission(self.position)

    # ------------------------------------------------------------- state machine

    def tick(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.5) if self.last_tick is not None else 0.0
        self.last_tick = now
        if self.phase in ('READY', 'DONE'):
            return
        if not self.fresh():
            return self.land('telemetry lost')
        if self.phase in STREAMING and self.state != 'mission':
            self.get_logger().error(f'{self.drone} left mission state ({self.state}): no longer commanding it')
            return self.finish(f'stopped: {self.drone} went {self.state}')
        if self.phase in STREAMING and now - self.flight_start > self.max_time:
            return self.land(f'max_time ({self.max_time:.0f} s) reached')

        getattr(self, 'phase_' + self.phase.lower())(dt)

        if self.phase in STREAMING:
            self.publish_setpoint()

    def phase_arming(self, dt):
        # COMMAND_ARM prepares the firmware; PX4 is not armed yet, so a failure needs no landing.
        if self.check():
            self.check = retry(lambda: self.send('COMMAND_MISSION_START'), lambda: self.state == 'mission')
            self.set_phase('STARTING')
        elif self.elapsed() > 20.0:
            self.finish(f'{self.drone} did not prepare (state {self.state})')

    def phase_starting(self, dt):
        # MISSION_START arms PX4 and climbs to 1.5 m; the firmware follows setpoints after that.
        if self.check():
            self.setpoint = (0.0, 0.0, min(self.height, 1.5))
            self.set_phase('TAKEOFF')
        elif self.elapsed() > 20.0:
            self.land(f'{self.drone} did not start (state {self.state})')

    def phase_takeoff(self, dt):
        if self.elapsed() < self.takeoff_time:
            return
        here = self.here()
        if distance(here, self.setpoint) <= max(self.tolerance, 0.5):
            route, _ = self.route_after_takeoff(here[2])
            self.carrot = Carrot(self.setpoint, route, self.speed, self.lookahead)
            self.set_phase('SEARCH')
        elif self.elapsed() > self.takeoff_time + 30.0:
            self.land('takeoff timed out')

    def phase_search(self, dt):
        self.setpoint = self.carrot.step(self.here(), dt)
        if self.carrot.finished and distance(self.here(), self.setpoint) <= self.tolerance:
            self.outcome = 'grid done'
            self.land(None)

    def phase_landing(self, dt):
        if self.check():
            self.finish(self.outcome or 'landed')
        elif self.elapsed() > 10.0:
            self.get_logger().error('E-LAND not acknowledged: land it from the RViz panel or the RC')
            self.finish('E-LAND not acknowledged')

    def land(self, reason):
        """E-LAND where it is (if it may be flying), then finish."""
        if reason:
            self.get_logger().warn(f'Landing: {reason}')
            self.outcome = reason
        if self.phase in ('ARMING', 'LANDING', 'DONE'):
            return self.finish(reason)
        self.check = retry(lambda: self.send('COMMAND_ELAND'), lambda: self.state in ('landing', 'disarmed'),
                           period=0.5)
        self.set_phase('LANDING')

    def finish(self, outcome):
        self.set_phase('DONE')
        flown = f' after {time.monotonic() - self.flight_start:.0f} s' if self.flight_start else ''
        self.get_logger().info(f'Grid search over{flown}: {outcome}.')

    # ------------------------------------------------------------------ output

    def publish_setpoint(self):
        north, east, up = self.frame.to_local(self.setpoint)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'px4_local_ned'   # firmware convention: x North, y East, z Up
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(north), float(east), float(up)
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = yaw_to_quaternion(self.hold_heading)   # hold the start heading
        self.control_pub.publish(msg)

    def report(self):
        if self.position is None or self.heading is None:
            self.get_logger().warn(f'Waiting for /{self.drone}/position and /{self.drone}/attitude')
            return
        line = f'[{self.phase}] {self.drone} {self.state or "?"}, height {self.position[2]:.2f} m'
        if not self.fresh():
            line += ' (STALE)'
        if self.frame is not None:
            f, r, _ = self.here()
            line += f' | {f:+.1f} m forward, {r:+.1f} m right of the start'
        if self.phase == 'SEARCH':
            c = self.carrot
            lag = distance(self.here(), self.setpoint)
            line += (f' | {100 * c.travelled / max(c.total, 1e-9):.0f}% done, '
                     f'{c.remaining / self.speed / 60:.1f} min left, {lag:.2f} m behind the setpoint'
                     + (' (waiting for it)' if c.waiting else ''))
        self.get_logger().info(line)

    def on_interrupt(self):
        """Ctrl-C: if the child may be flying, E-LAND it before exiting."""
        if self.phase in STREAMING or self.phase == 'STARTING' or self.state == 'mission':
            for _ in range(3):
                self.send('COMMAND_ELAND')
                time.sleep(0.1)
            self.get_logger().warn('Ctrl-C: E-LAND sent')


def main():
    # Keep the context alive on Ctrl-C so on_interrupt can still publish E-LAND: rclpy's own
    # handler would shut ROS down first. Ours raise KeyboardInterrupt on SIGINT and SIGTERM
    # (ros2 launch's follow-up).
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = GridSearch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.on_interrupt()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
