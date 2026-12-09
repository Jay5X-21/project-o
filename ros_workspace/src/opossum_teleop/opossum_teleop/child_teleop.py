#!/usr/bin/env python3
"""Fly the child drone by hand with an Xbox controller.

    ros2 launch opossum_teleop child_teleop.launch.py

Controls (Mode 2; the right stick moves the drone relative to its nose)
    X            take off: COMMAND_ARM, COMMAND_MISSION_START, then child_link arms PX4 and
                 climbs to 1.5 m. The sticks come alive as soon as it is there (at most
                 takeoff_time, 7 s, after the start). If the child is already flying (state
                 mission), X takes over from where it is instead.
    A            KILL: COMMAND_KILL, motors off at once. The drone falls.
    B            land where it is: COMMAND_ELAND (PX4 land mode).
    Y            land on the parent's platform, guided by its tags (below). Y again, or
                 any stick, hands the drone back to you where it is.
    left stick   up / down: climb / descend; left / right: turn
    right stick  up / down: forward / back; left / right: slide left / right
    Sticks centred: the drone brakes and holds where it stops.

Landing on the platform (Y)
    Needs child_vision running (ros2 launch opossum_gcs vision.launch.py) and the platform
    in view when you press Y: fly over it first. The landing of reciever/cube_mission.py
    (docking.py): the drone stops, slides over the platform centre and only comes down
    while centred on it, climbing back a little if it drifts off. When it is a few cm above
    the height it took off from, centred, the motors are cut (COMMAND_KILL). No fix for a
    second: it goes to dock_search_height and waits for one. Not down within dock_timeout:
    E-LAND. The landing heights are relative to the local Up read at takeoff (X), so Y only
    works after a takeoff with X, on the ground or on the platform.

How it flies
    The sticks set the drone's velocity: /gcs/<drone>/velocity, which child_link sends to PX4
    as a velocity setpoint as soon as it arrives (each /joy message, and at `rate`). Full
    stick is max_speed (climb_rate, yaw_rate_deg); forward and sideways follow the drone's
    nose. Let go and the drone brakes; once it is slower than stop_speed (or after stop_time)
    it holds that position (/gcs/<drone>/control), and the left stick still turns it there.
    Toward the fence (max_distance from the takeoff spot, min_height to max_height, local Up
    as on /<drone>/position) the velocity is slowed down, so the drone stops at the fence.

Failsafes
    - No /joy for joy_timeout: the sticks count as centred (brake and hold).
    - No /joy for joy_lost_land while flying: E-LAND. A platform landing carries on.
    - Stale telemetry: zero velocity, or the hold. If /velocity stops, child_link holds the
      drone where it is (after 0.3 s); if Wi-Fi drops, the Pi's relay brakes it to zero
      velocity and lands it after 2 s.
    - The child leaves mission state (E-LAND / KILL from the RViz panel, a PX4 or relay failsafe):
      this node stops sending setpoints until X.
    - Ctrl-C while this node flies the child: E-LAND.

Do not run this while the coordinator or child_ball_test flies the child: they also send
setpoints. Without hardware, run `ros2 run opossum_gcs sim_node` for a simulated child.

Topics (drone = drone_1)
    in:  /joy, /<drone>/state, /<drone>/position (N, E, Up), /<drone>/attitude (roll, pitch, yaw),
         /gcs/vision/<drone>/platform (child_vision: platform centre, local frame)
    out: /gcs/<drone>/command, /gcs/<drone>/velocity (sticks), /gcs/<drone>/control (hold, takeoff,
         platform landing)
"""

import math
import signal
import time
from dataclasses import fields

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from opossum_teleop.docking import DockParams, Docking
from opossum_teleop.sticks import (Limits, Speedometer, clamp_setpoint, deadzone, fence_velocity,
                                   stick_velocity, wrap_angle, yaw_to_quaternion)

# Phases in which this node streams setpoints to a flying child.
STREAMING = ('TAKEOFF', 'FLYING', 'DOCKING')

# Phases that need the controller (losing it lands the drone).
PILOTED = ('TAKEOFF', 'FLYING')

# Phases in which this node is flying the child (Ctrl-C lands it).
IN_CHARGE = ('STARTING', 'TAKEOFF', 'FLYING', 'DOCKING', 'LANDING')


class Retry:
    """Re-sends a command every `period` s until done() or `timeout` s have passed.

    child_link's command subscription is best effort, so one send is not enough.
    poll() returns True once done, False once timed out and None while waiting.
    """

    def __init__(self, send, done, period, timeout):
        self.send = send
        self.done = done
        self.period = period
        self.deadline = time.monotonic() + timeout
        self.last = None

    def poll(self):
        if self.done():
            return True

        now = time.monotonic()

        if now > self.deadline:
            return False

        if self.last is None or now - self.last >= self.period:
            self.send()
            self.last = now

        return None


class ChildTeleop(Node):

    def __init__(self):
        super().__init__('child_teleop')

        p = lambda name, default: self.declare_parameter(name, default).value
        self.drone = p('drone', 'drone_1')
        self.rate = p('rate', 20.0)

        # Controller. Defaults: joy's game_controller_node, whose Xbox layout is the same over
        # USB and Bluetooth. ROS joy convention: stick up and stick left are positive.
        self.axis_forward = p('axis_forward', 3)       # right stick up / down
        self.axis_right = p('axis_right', 2)           # right stick left / right
        self.axis_up = p('axis_up', 1)                 # left stick up / down
        self.axis_yaw = p('axis_yaw', 0)               # left stick left / right
        self.button_takeoff = p('button_takeoff', 2)   # X
        self.button_land = p('button_land', 1)         # B
        self.button_kill = p('button_kill', 0)         # A
        self.button_dock = p('button_dock', 3)         # Y
        self.deadzone = p('deadzone', 0.1)
        self.joy_timeout = p('joy_timeout', 0.5)
        self.joy_lost_land = p('joy_lost_land', 5.0)

        # Flight
        self.max_speed = p('max_speed', 1.0)
        self.climb_rate = p('climb_rate', 0.5)
        self.yaw_rate = math.radians(p('yaw_rate_deg', 45.0))
        self.max_distance = p('max_distance', 5.0)
        self.min_height = p('min_height', 0.5)
        self.max_height = p('max_height', 3.0)
        self.takeoff_height = p('takeoff_height', 1.5)
        self.takeoff_time = p('takeoff_time', 7.0)
        self.takeoff_tolerance = p('takeoff_tolerance', 0.15)
        self.stop_speed = p('stop_speed', 0.15)
        self.stop_time = p('stop_time', 1.5)
        self.telemetry_timeout = p('telemetry_timeout', 1.0)

        if not self.min_height <= self.takeoff_height <= self.max_height:
            raise ValueError('takeoff_height must be between min_height and max_height')

        # Platform landing: every DockParams field, as dock_<field>
        self.dock_params = DockParams(**{f.name: p('dock_' + f.name, getattr(DockParams, f.name))
                                         for f in fields(DockParams)})

        d = self.drone
        self.command_pub = self.create_publisher(String, f'/gcs/{d}/command', 10)
        self.control_pub = self.create_publisher(PoseStamped, f'/gcs/{d}/control', 10)
        self.velocity_pub = self.create_publisher(Twist, f'/gcs/{d}/velocity', 10)
        self.create_subscription(String, f'/{d}/state', self.on_state, 10)
        self.create_subscription(Vector3, f'/{d}/position', self.on_position, qos_profile_sensor_data)
        self.create_subscription(Vector3, f'/{d}/attitude', self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(Joy, p('joy_topic', 'joy'), self.on_joy, 10)
        self.create_subscription(PoseStamped, p('platform_topic', f'/gcs/vision/{d}/platform'),
                                 self.on_platform, 10)

        # Telemetry
        self.state = None
        self.position = None
        self.position_time = None
        self.heading = None          # PX4 yaw: clockwise from North
        self.heading_time = None
        self.platform = None         # (North, East) of the platform centre, from the last tag fix
        self.platform_time = None
        self.speedometer = Speedometer()

        # Controller
        self.axes = []
        self.buttons = None          # None until the first /joy: buttons already held then are not presses
        self.joy_time = None

        # Flight
        self.phase = 'IDLE'
        self.phase_start = time.monotonic()
        self.check = None            # Retry for the command of the current phase
        self.limits = None           # fence and speeds of the current flight
        self.setpoint = None         # (North, East, Up) to hold; None while the sticks fly it
        self.setpoint_heading = None
        self.stopping_since = None   # sticks let go, braking before the hold
        self.last_fly = None
        self.docked_up = None        # local Up at takeoff: the height the platform landing aims for
        self.docking = None          # Docking while landing on the platform
        self.last_tick = time.monotonic()

        self.create_timer(1.0 / self.rate, self.tick)

        self.get_logger().info(
            f'Flying {d} with the controller on /joy: X take off, B land, Y land on the platform, A KILL. '
            f'Left stick climb / turn, right stick forward / sideways. '
            f'Fence: {self.max_distance:.1f} m from takeoff, {self.min_height:.1f} to {self.max_height:.1f} m up.')

    # ------------------------------------------------------------------ inputs

    def on_state(self, msg):
        state = msg.data.strip().lower()

        if state != self.state:
            self.get_logger().info(f'{self.drone} state: {state}')

        self.state = state

    def on_position(self, msg):
        self.position = (msg.x, msg.y, msg.z)
        self.position_time = time.monotonic()
        self.speedometer.add(self.position_time, self.position)

    def on_attitude(self, msg):
        self.heading = msg.z
        self.heading_time = time.monotonic()

    def on_platform(self, msg):
        point = (msg.pose.position.x, msg.pose.position.y)
        if all(math.isfinite(v) for v in point):
            self.platform = point
            self.platform_time = time.monotonic()

    def on_joy(self, msg):
        previous = self.buttons
        self.axes = list(msg.axes)
        self.buttons = list(msg.buttons)
        self.joy_time = time.monotonic()

        if previous is None:
            return

        def pressed(i):
            was = i < len(previous) and previous[i]
            return 0 <= i < len(self.buttons) and self.buttons[i] and not was

        # Kill wins: with A and X down together the drone is killed, not launched.
        if pressed(self.button_kill):
            self.kill()
        elif pressed(self.button_land):
            self.land('B pressed')
        elif pressed(self.button_dock):
            self.dock()
        elif pressed(self.button_takeoff):
            self.takeoff()

        # Stick moves go out at once, not at the next tick.
        if self.phase == 'FLYING' and self.state == 'mission':
            self.fly(self.joy_time)

    # ---------------------------------------------------------------- buttons

    def takeoff(self):
        if self.phase != 'IDLE':
            self.get_logger().warn(f'Takeoff ignored: busy ({self.phase})')
            return

        problem = self.telemetry_problem()

        if problem:
            self.get_logger().error(f'Not taking off: {problem}')
            return

        north, east, up = self.position
        self.limits = Limits(home=(north, east), speed=self.max_speed, climb_rate=self.climb_rate,
                             yaw_rate=self.yaw_rate, max_distance=self.max_distance,
                             min_height=self.min_height, max_height=self.max_height)
        self.setpoint_heading = self.heading

        if self.state == 'mission':
            # Already flying (this node restarted, or something else launched it): take over here.
            # Its resting height is unknown, so Y can't land it on the platform.
            self.setpoint = clamp_setpoint((north, east, up), self.limits)
            self.docked_up = None
            self.get_logger().warn(f'{self.drone} is already flying: taking over where it is')
            self.set_phase('FLYING')
            return

        if self.state not in ('disarmed', 'armed', 'killed'):
            self.get_logger().error(f'Not taking off: {self.drone} is {self.state}')
            return

        # The rangefinder's reading at rest: the platform landing cuts the motors just above it.
        self.docked_up = up

        # Hold over the takeoff spot until the sticks come alive.
        self.setpoint = (north, east, self.takeoff_height)
        self.check = Retry(lambda: self.send('COMMAND_ARM'), lambda: self.state in ('armed', 'mission'),
                           period=1.0, timeout=10.0)
        self.set_phase('ARMING')

    def land(self, reason):
        if self.phase == 'KILLING':
            return

        if self.phase == 'IDLE' and self.state not in ('armed', 'mission', 'returning_home'):
            self.get_logger().info(f'Land ignored: {self.drone} is {self.state}')
            return

        self.get_logger().warn(f'E-LAND: {reason}')
        self.check = Retry(lambda: self.send('COMMAND_ELAND'),
                           lambda: self.state in ('landing', 'disarmed', 'killed'), period=0.5, timeout=10.0)
        self.set_phase('LANDING')

    def dock(self):
        if self.phase == 'DOCKING':
            self.get_logger().warn('Platform landing cancelled (Y): back to the sticks')
            return self.fly_by_hand()

        if self.phase != 'FLYING':
            self.get_logger().warn(f'Platform landing ignored: {self.phase}, not flying by hand')
            return

        if self.docked_up is None:
            self.get_logger().error('Platform landing needs the height at takeoff: only after a takeoff with X')
            return

        now = time.monotonic()

        if self.platform_time is None or now - self.platform_time > self.dock_params.lost_time:
            self.get_logger().error('Platform landing: no platform fix. Fly over the platform until '
                                    f'child_vision sees it (/gcs/vision/{self.drone}/platform)')
            return

        if self.position_time is None or now - self.position_time > self.telemetry_timeout:
            self.get_logger().error('Platform landing: position telemetry is stale')
            return

        # Stop where the drone is and take it from there.
        self.docking = Docking(self.position, self.docked_up, self.dock_params)
        self.setpoint = tuple(self.docking.setpoint)
        n, e = self.platform
        self.get_logger().info(f'Landing on the platform at N={n:.2f} E={e:.2f} '
                               f'({math.dist(self.position[:2], self.platform):.2f} m away). Y or sticks: cancel')
        self.set_phase('DOCKING')

    def fly_by_hand(self):
        """Back to the sticks, holding where the platform landing had got to."""
        self.docking = None
        self.set_phase('FLYING')

    def kill(self, reason='KILL'):
        self.get_logger().error(f'{reason}: motors off')
        self.send('COMMAND_KILL')   # at once, even if child_link already reports killed
        self.check = Retry(lambda: self.send('COMMAND_KILL'), lambda: self.state == 'killed',
                           period=0.2, timeout=3.0)
        self.set_phase('KILLING')

    # ----------------------------------------------------------------- helpers

    def telemetry_problem(self):
        if self.position is None or self.heading is None:
            return f'no telemetry on /{self.drone}/position and /attitude'

        now = time.monotonic()

        if now - self.position_time > self.telemetry_timeout or now - self.heading_time > self.telemetry_timeout:
            return 'telemetry is stale'

        return None

    def sticks(self, now):
        """(forward, right, up, yaw_right), each -1 to 1. Centred if the controller went quiet."""
        if self.joy_time is None or now - self.joy_time > self.joy_timeout:
            return 0.0, 0.0, 0.0, 0.0

        def axis(i):
            return deadzone(self.axes[i], self.deadzone) if 0 <= i < len(self.axes) else 0.0

        # ROS joy: stick up and stick left are positive.
        return axis(self.axis_forward), -axis(self.axis_right), axis(self.axis_up), -axis(self.axis_yaw)

    def send(self, command):
        self.command_pub.publish(String(data=command))
        self.get_logger().info(f'Sent {command}')

    def set_phase(self, phase):
        self.phase = phase
        self.phase_start = time.monotonic()
        self.stopping_since = self.last_fly = None
        self.get_logger().info(f'--- {phase}')

    def elapsed(self):
        return time.monotonic() - self.phase_start

    # ------------------------------------------------------------- state machine

    def tick(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.2)   # a stalled timer must not make the setpoint jump
        self.last_tick = now

        if self.phase == 'IDLE':
            return

        if self.phase in STREAMING:
            # E-LAND / KILL from the RViz panel or a failsafe: hands off.
            if self.state != 'mission':
                self.get_logger().warn(f'{self.drone} left mission state ({self.state}): hands off until X')
                return self.set_phase('IDLE')

            if (self.phase in PILOTED and self.joy_lost_land > 0.0
                    and (self.joy_time is None or now - self.joy_time > self.joy_lost_land)):
                return self.land('controller lost')

        getattr(self, 'phase_' + self.phase.lower())(now, dt)

        if self.phase in ('TAKEOFF', 'DOCKING'):     # FLYING publishes in fly()
            self.publish_setpoint()

    def phase_arming(self, now, dt):
        # COMMAND_ARM only prepares child_link (it starts streaming setpoints); PX4 is not armed yet.
        result = self.check.poll()

        if result:
            self.check = Retry(lambda: self.send('COMMAND_MISSION_START'), lambda: self.state == 'mission',
                               period=1.0, timeout=10.0)
            self.set_phase('STARTING')
        elif result is False:
            self.get_logger().error(f'Takeoff failed: {self.drone} did not prepare (state {self.state})')
            self.set_phase('IDLE')

    def phase_starting(self, now, dt):
        # MISSION_START: child_link switches PX4 to offboard, arms it and climbs.
        result = self.check.poll()

        if result:
            self.get_logger().info(f'Taking off: sticks live at '
                                   f'{self.takeoff_height - self.takeoff_tolerance:.2f} m up')
            self.set_phase('TAKEOFF')
        elif result is False:
            self.land(f'{self.drone} did not start (state {self.state})')

    def phase_takeoff(self, now, dt):
        # child_link flies the climb (it ends its climb at the same height), then holds our
        # setpoint over the takeoff spot.
        there = self.position is not None and self.position[2] >= self.takeoff_height - self.takeoff_tolerance
        if there or self.elapsed() >= self.takeoff_time:
            self.get_logger().info(f'Sticks live, {self.elapsed():.1f} s after the start')
            self.set_phase('FLYING')

    def phase_flying(self, now, dt):
        # /joy usually got there first (on_joy); this keeps the stream going without it.
        if self.last_fly is None or now - self.last_fly >= 0.5 / self.rate:
            self.fly(now)

    def fly(self, now):
        """The sticks set the velocity. Let go: brake, then hold where the drone stopped."""
        dt = min(now - self.last_fly, 0.2) if self.last_fly is not None else 0.0
        self.last_fly = now
        sticks = self.sticks(now)
        forward, right, up, yaw_right = sticks

        problem = self.telemetry_problem()
        if problem:
            self.get_logger().warn(f'{problem}: stopping', throttle_duration_sec=2.0)
            if self.setpoint is not None:
                return self.publish_setpoint()
            return self.publish_velocity((0.0, 0.0, 0.0, 0.0))

        if forward or right or up:
            self.setpoint = None
            self.stopping_since = None
            velocity = stick_velocity(sticks, self.heading, self.limits)
            return self.publish_velocity(fence_velocity(velocity, self.position, self.limits))

        if self.setpoint is None:
            # Just let go: brake until it has (nearly) stopped, then hold there.
            if self.stopping_since is None:
                self.stopping_since = now
            speed = self.speedometer.speed(now)
            if (speed is None or speed > self.stop_speed) and now - self.stopping_since < self.stop_time:
                return self.publish_velocity((0.0, 0.0, 0.0, yaw_right * self.yaw_rate))
            self.setpoint = clamp_setpoint(self.position, self.limits)
            self.setpoint_heading = self.heading
            self.stopping_since = None

        # Holding: the left stick still turns it.
        self.setpoint_heading = wrap_angle(self.setpoint_heading + yaw_right * self.yaw_rate * dt)
        self.publish_setpoint()

    def phase_docking(self, now, dt):
        if any(self.sticks(now)):
            self.get_logger().warn('Platform landing cancelled (sticks): back to the sticks')
            return self.fly_by_hand()

        if self.position_time is None or now - self.position_time > self.telemetry_timeout:
            self.get_logger().warn('Position telemetry stale: holding the setpoint', throttle_duration_sec=2.0)
            return

        age = now - self.platform_time if self.platform_time is not None else math.inf
        action, status = self.docking.step(dt, self.position, self.platform, age)
        self.setpoint = tuple(self.docking.setpoint)

        if action == 'cut':
            self.docking = None
            self.kill(f'On the platform ({status})')
        elif action == 'timeout':
            self.docking = None
            self.land(f'platform landing: {status}')
        else:
            self.get_logger().info(f'Platform landing: {status}', throttle_duration_sec=1.0)

    def phase_landing(self, now, dt):
        result = self.check.poll()

        if result:
            self.set_phase('IDLE')
        elif result is False:
            self.get_logger().error(f'E-LAND not confirmed ({self.drone} is {self.state}): '
                                    'press B again, or A to kill')
            self.set_phase('IDLE')

    def phase_killing(self, now, dt):
        result = self.check.poll()

        if result:
            self.set_phase('IDLE')
        elif result is False:
            self.get_logger().error(f'KILL not confirmed ({self.drone} is {self.state}): press A again')
            self.set_phase('IDLE')

    # ------------------------------------------------------------------ output

    def publish_setpoint(self):
        north, east, up = self.setpoint

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'px4_local_ned'   # child_link convention: x North, y East, z Up
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(north), float(east), float(up)
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = yaw_to_quaternion(self.setpoint_heading)
        self.control_pub.publish(msg)

    def publish_velocity(self, velocity):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z = (float(v) for v in velocity)
        self.velocity_pub.publish(msg)

    def on_interrupt(self):
        """Ctrl-C: if this node is flying the child, E-LAND it before exiting."""
        if self.phase in IN_CHARGE:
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
    node = ChildTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.on_interrupt()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
