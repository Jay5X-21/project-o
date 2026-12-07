#!/usr/bin/env python3
"""Child ball test: check the child's ball detection by hand, then in a short flight.

    ros2 launch opossum_gcs child_ball_test.launch.py              # watch: never commands the drone
    ros2 launch opossum_gcs child_ball_test.launch.py fly:=true    # search flight, after:
    ros2 topic pub --once /gcs/child_ball_test/start std_msgs/msg/Empty

Watch (fly:=false, the default)
    Nothing is sent to the drone. Power the child (props off) and hold it over the ball:
    once a second this prints its height, how many ball detections per second, and where
    the ball is: forward / right of the drone and in its local frame. Checks:
      - camera right over the ball: forward and right both near 0;
      - move the ball toward the nose: forward grows; toward the right side: right grows.
        If not, camera_yaw_deg in gcs.yaml (child_vision) is wrong.

Fly (fly:=true)
    Watches like above until started, then, from where the child sits:
    1. TAKEOFF    COMMAND_ARM, COMMAND_MISSION_START, climb to search_height.
    2. SEARCH     lawnmower over search_box: forward / right of the takeoff spot, along the
                  child's heading at takeoff, lanes lane_spacing apart.
    3. APPROACH   ball confirmed (confirm_detections within confirm_window, inside the box
                  +- ball_margin): fly over it at hover_height.
    4. HOVER      hold hover_time, recording where each detection puts the ball relative
                  to the drone. Right over it, a good detection reads near 0.
    5. SIDESTEP   move land_offset back toward the takeoff spot: never land on the ball.
    6. LANDING    COMMAND_ELAND.
    Ball not found by the end of the sweep, a timeout, stale telemetry or Ctrl-C: E-LAND
    where it is. If the child leaves mission state on its own (E-LAND / KILL from the RViz
    panel, a firmware failsafe), the test stops commanding it.

Topics (drone = drone_1)
    in:  /<drone>/state, /<drone>/position (N, E, Up), /<drone>/attitude (roll, pitch, yaw),
         /gcs/vision/<drone>/ball (child_vision, ball_detection: shape)
    out: /gcs/<drone>/command, /gcs/<drone>/control (fly only)
"""

import math
import signal
import statistics
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty, String

from opossum_gcs.drone_utils import MissionFrame, distance, retry, step_toward
from opossum_gcs.geometry import yaw_to_quaternion

# Phases in which the test streams setpoints to a flying child.
STREAMING = ('TAKEOFF', 'SEARCH', 'APPROACH', 'HOVER', 'SIDESTEP')


def lawnmower(box, spacing, height):
    """Lanes along forward, stepping right: [(forward, right, height), ...]."""
    f_min, f_max, r_min, r_max = box
    lanes = []
    r = r_min
    while r < r_max - 0.05:
        lanes.append(r)
        r += spacing
    lanes.append(r_max)

    route = []
    for i, r in enumerate(lanes):
        ends = (f_min, f_max) if i % 2 == 0 else (f_max, f_min)
        route += [(ends[0], r, height), (ends[1], r, height)]
    return route


class ChildBallTest(Node):

    def __init__(self):
        super().__init__('child_ball_test')

        p = lambda name, default: self.declare_parameter(name, default).value
        self.drone = p('drone', 'drone_1')
        self.fly = p('fly', False)
        rate = p('rate', 10.0)
        self.search_height = p('search_height', 1.5)
        self.search_box = [float(v) for v in p('search_box', [0.5, 3.0, -1.0, 1.0])]
        self.lane_spacing = p('lane_spacing', 1.0)
        self.lookahead = p('lookahead', 0.5)
        self.tolerance = p('waypoint_tolerance', 0.2)
        self.takeoff_time = p('takeoff_time', 7.0)
        self.hover_height = p('hover_height', 1.5)
        self.hover_time = p('hover_time', 10.0)
        self.land_offset = p('land_offset', 1.0)
        self.confirm_detections = p('confirm_detections', 3)
        self.confirm_window = p('confirm_window', 2.0)
        self.ball_margin = p('ball_margin', 1.0)
        self.telemetry_timeout = p('telemetry_timeout', 1.0)
        self.leg_timeout = p('leg_timeout', 30.0)
        self.search_timeout = p('search_timeout', 180.0)

        if len(self.search_box) != 4:
            raise ValueError('search_box must be [forward_min, forward_max, right_min, right_max]')

        d = self.drone
        self.command_pub = self.create_publisher(String, f'/gcs/{d}/command', 10)
        self.control_pub = self.create_publisher(PoseStamped, f'/gcs/{d}/control', 10)
        self.create_subscription(String, f'/{d}/state', self.on_state, 10)
        self.create_subscription(Vector3, f'/{d}/position', self.on_position, qos_profile_sensor_data)
        self.create_subscription(Vector3, f'/{d}/attitude', self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, f'/gcs/vision/{d}/ball', self.on_ball, 10)
        if self.fly:
            self.create_subscription(Empty, '/gcs/child_ball_test/start', self.on_start, 10)

        # Telemetry
        self.state = None
        self.position = None
        self.position_time = None
        self.heading = None
        self.detections = []        # (monotonic time, (N, E, Up)) from the last few seconds

        # Flight
        self.phase = 'READY' if self.fly else 'WATCH'
        self.phase_start = time.monotonic()
        self.frame = None           # takeoff spot and heading: (forward, right, Up) <-> local
        self.route = []             # waypoints left, (forward, right, Up)
        self.check = None           # retry() check for the command of the current phase
        self.ball = None            # (forward, right) of the takeoff spot, once confirmed
        self.hover_offsets = []     # (forward, right) of the ball from the drone while hovering
        self.outcome = None

        self.create_timer(1.0 / rate, self.tick)
        self.create_timer(1.0, self.report)

        if self.fly:
            self.get_logger().warn(
                'FLY mode: the child takes off when you run\n'
                '    ros2 topic pub --once /gcs/child_ball_test/start std_msgs/msg/Empty\n'
                f'  search box {self.search_box} (forward_min, forward_max, right_min, right_max from the '
                f'takeoff spot) at {self.search_height:.1f} m. RViz panel E-LAND / KILL CHILD stay live.')
        else:
            self.get_logger().info('WATCH mode: nothing is sent to the drone')

    # ------------------------------------------------------------------ inputs

    def on_state(self, msg):
        if msg.data != self.state:
            self.get_logger().info(f'{self.drone} state: {msg.data}')
        self.state = msg.data

    def on_position(self, msg):
        self.position = (msg.x, msg.y, msg.z)
        self.position_time = time.monotonic()

    def on_attitude(self, msg):
        self.heading = msg.z        # PX4 yaw: clockwise from North

    def on_ball(self, msg):
        point = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)
        if not all(math.isfinite(v) for v in point):
            return
        now = time.monotonic()
        self.detections = [(t, q) for t, q in self.detections if now - t <= 5.0] + [(now, point)]

        if self.phase == 'SEARCH':
            self.try_confirm(now)
        elif self.phase == 'HOVER' and self.ready():
            self.hover_offsets.append(self.relative(point))

    def on_start(self, _msg):
        if self.phase != 'READY':
            self.get_logger().warn(f'Start ignored: already {self.phase}')
            return
        problem = self.start_problem()
        if problem:
            self.get_logger().error(f'Not starting: {problem}')
            return
        n, e, _ = self.position
        self.frame = MissionFrame((n, e, 0.0), self.heading)   # z stays absolute Up
        self.check = retry(lambda: self.send('COMMAND_ARM'), lambda: self.state in ('armed', 'mission'))
        self.set_phase('ARMING')

    # ----------------------------------------------------------------- helpers

    def ready(self):
        return self.position is not None and self.heading is not None

    def fresh(self):
        return self.position_time is not None and time.monotonic() - self.position_time <= self.telemetry_timeout

    def start_problem(self):
        if not self.ready():
            return f'no telemetry on /{self.drone}/position and /attitude'
        if not self.fresh():
            return 'telemetry is stale'
        if self.state not in ('disarmed', 'armed'):
            return f'{self.drone} is {self.state}, not disarmed'
        return None

    def relative(self, point):
        """(forward, right) of a local point from the drone, along its current heading."""
        dn, de = point[0] - self.position[0], point[1] - self.position[1]
        c, s = math.cos(self.heading), math.sin(self.heading)
        return dn * c + de * s, -dn * s + de * c

    def recent(self, window):
        now = time.monotonic()
        return [q for t, q in self.detections if now - t <= window]

    def send(self, command):
        self.command_pub.publish(String(data=command))
        self.get_logger().info(f'Sent {command}')

    def set_phase(self, phase):
        self.phase = phase
        self.phase_start = time.monotonic()
        self.get_logger().info(f'--- {phase}')

    def elapsed(self):
        return time.monotonic() - self.phase_start

    def arrived(self):
        if len(self.route) != 1:
            return False
        return distance(self.position, self.frame.to_local(self.route[0])) <= self.tolerance

    # ------------------------------------------------------------- state machine

    def tick(self):
        if self.phase in ('WATCH', 'READY', 'DONE'):
            return

        if not self.fresh():
            return self.land('telemetry lost')

        # E-LAND / KILL from the panel or a firmware failsafe: hands off.
        if self.phase in STREAMING and self.state != 'mission':
            self.get_logger().error(f'{self.drone} left mission state ({self.state}): no longer commanding it')
            return self.finish(f'stopped: {self.drone} went {self.state}')

        handler = getattr(self, 'phase_' + self.phase.lower())
        handler()

        if self.phase in STREAMING:
            self.publish_setpoint()

    def phase_arming(self):
        # COMMAND_ARM prepares the firmware; PX4 is not armed yet, so a failure needs no landing.
        if self.check():
            self.check = retry(lambda: self.send('COMMAND_MISSION_START'), lambda: self.state == 'mission')
            self.set_phase('STARTING')
        elif self.elapsed() > 20.0:
            self.finish(f'{self.drone} did not prepare (state {self.state})')

    def phase_starting(self):
        # MISSION_START arms PX4 and climbs; the firmware follows setpoints after that.
        if self.check():
            self.route = [(0.0, 0.0, self.search_height)]
            self.set_phase('TAKEOFF')
        elif self.elapsed() > 20.0:
            self.land(f'{self.drone} did not start (state {self.state})')

    def phase_takeoff(self):
        if self.elapsed() >= self.takeoff_time and self.arrived():
            self.route = lawnmower(self.search_box, self.lane_spacing, self.search_height)
            self.set_phase('SEARCH')
        elif self.elapsed() > self.takeoff_time + self.leg_timeout:
            self.land('takeoff timed out')

    def phase_search(self):
        if self.ball is not None:
            return                                  # try_confirm moved on to APPROACH
        if self.arrived():
            self.land('sweep done, ball not found')
        elif self.elapsed() > self.search_timeout:
            self.land('search timed out')

    def try_confirm(self, now):
        recent = [q for t, q in self.detections if now - t <= self.confirm_window]
        if len(recent) < self.confirm_detections:
            return
        n = statistics.median(q[0] for q in recent)
        e = statistics.median(q[1] for q in recent)
        x, y, _ = self.frame.to_mission((n, e, 0.0))
        f_min, f_max, r_min, r_max = self.search_box
        m = self.ball_margin
        if not (f_min - m <= x <= f_max + m and r_min - m <= y <= r_max + m):
            self.get_logger().warn(f'Ball seen {x:.1f} m forward, {y:.1f} m right of takeoff: outside the '
                                   'search box, ignored', throttle_duration_sec=2.0)
            return
        self.ball = (x, y)
        self.get_logger().info(f'BALL CONFIRMED ({len(recent)} detections in {self.confirm_window:.0f} s): '
                               f'{x:.2f} m forward, {y:.2f} m right of takeoff (N {n:.2f} E {e:.2f})')
        self.route = [(x, y, self.hover_height)]
        self.set_phase('APPROACH')

    def phase_approach(self):
        if self.arrived():
            self.hover_offsets = []
            self.set_phase('HOVER')
        elif self.elapsed() > self.leg_timeout:
            self.land('could not reach the ball')

    def phase_hover(self):
        if self.elapsed() < self.hover_time:
            return
        self.report_hover()
        # Land toward the takeoff spot, land_offset from the ball, never on it.
        bx, by = self.ball
        length = math.hypot(bx, by)
        if length > 1e-3:
            land = (bx - bx / length * self.land_offset, by - by / length * self.land_offset)
        else:
            land = (bx - self.land_offset, by)
        self.route = [(land[0], land[1], self.hover_height)]
        self.set_phase('SIDESTEP')

    def phase_sidestep(self):
        if self.arrived() or self.elapsed() > 15.0:
            self.land(None)

    def phase_landing(self):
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
        ball = 'not found' if self.ball is None else f'{self.ball[0]:.2f} m forward, {self.ball[1]:.2f} m right of takeoff'
        self.get_logger().info(f'Test over: {outcome}. Ball: {ball}.')

    # ------------------------------------------------------------------ output

    def publish_setpoint(self):
        # Fly the route: next waypoint once close, setpoint at most lookahead ahead (~speed).
        while len(self.route) > 1 and distance(self.position, self.frame.to_local(self.route[0])) <= self.tolerance:
            self.route.pop(0)
        goal = self.frame.to_local(self.route[0])
        north, east, up = step_toward(self.position, goal, self.lookahead)

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'px4_local_ned'   # firmware convention: x North, y East, z Up
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(north), float(east), float(up)
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = yaw_to_quaternion(self.frame.heading)   # hold the takeoff heading
        self.control_pub.publish(msg)

    def report(self):
        if not self.ready():
            self.get_logger().warn(f'Waiting for /{self.drone}/position and /{self.drone}/attitude')
            return
        line = f'[{self.phase}] {self.drone} {self.state or "?"}, height {self.position[2]:.2f} m'
        if not self.fresh():
            line += ' (STALE)'
        recent = self.recent(1.0)
        if recent:
            last = recent[-1]
            fwd, right = self.relative(last)
            line += (f' | ball {len(recent)}/s: {fwd:+.2f} m forward, {right:+.2f} m right of the drone '
                     f'(N {last[0]:.2f} E {last[1]:.2f} U {last[2]:.2f})')
        elif self.detections:
            line += f' | no ball for {time.monotonic() - self.detections[-1][0]:.1f} s'
        else:
            line += ' | no ball yet'
        self.get_logger().info(line)

    def report_hover(self):
        n = len(self.hover_offsets)
        if n < 2:
            self.get_logger().warn(f'HOVER: only {n} detections over the ball')
            return
        fwd = [o[0] for o in self.hover_offsets]
        right = [o[1] for o in self.hover_offsets]
        self.get_logger().info(
            f'HOVER over the ball: {n} detections ({n / self.hover_time:.1f}/s); ball relative to the drone '
            f'{statistics.mean(fwd):+.2f} +- {statistics.stdev(fwd):.2f} m forward, '
            f'{statistics.mean(right):+.2f} +- {statistics.stdev(right):.2f} m right (0 = right below)')

    def on_interrupt(self):
        """Ctrl-C: if the child may be flying, E-LAND it before exiting."""
        if self.fly and (self.phase in STREAMING or self.phase == 'STARTING' or self.state == 'mission'):
            for _ in range(3):
                self.send('COMMAND_ELAND')
                time.sleep(0.1)
            self.get_logger().warn('Ctrl-C: E-LAND sent')


def main():
    # Keep the context alive on Ctrl-C so on_interrupt can still publish E-LAND: rclpy's own
    # handler would shut ROS down first. Ours raise KeyboardInterrupt on SIGINT (Ctrl-C, even
    # if the shell started us with SIGINT ignored) and SIGTERM (ros2 launch's follow-up).
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = ChildBallTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.on_interrupt()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
