#!/usr/bin/env python3
"""Out-and-back test: take off from the platform, fly OUT_DISTANCE in +X
(North), come back, and land on the platform guided by its tags.

Run child_vision first (ros2 launch opossum_gcs vision.launch.py): the landing
uses its platform fixes on /gcs/vision/drone_1/platform.

Positions are PX4 local coordinates: X = North, Y = East, Z positive UP. The
firmware climbs to 1.5 m on its own after COMMAND_MISSION_START, then follows
our setpoints. Local z comes from the downward rangefinder, so over the
platform z minus the launch z (read while docked) is the height above the
docked position.

Landing: the tag fixes steer the setpoint over the platform centre, and it only
comes down while the drone is centred on it, to a tolerance that shrinks with
height as the camera's view does. Well off centre, it climbs to keep the
platform in view. Below BLIND_HEIGHT the markers leave the camera frame, so the
last fix is used. At CUT_HEIGHT above the docked height, centred, the motors
are cut (COMMAND_KILL, a force disarm: a plain disarm is refused while PX4
thinks it's flying).
"""

import math
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped, Vector3
from std_msgs.msg import String

OUT_DISTANCE = 1.0      # m in +X (North)
FLY_HEIGHT = 1.0        # m above the launch point
TAKEOFF_WAIT = 7.0      # s, the firmware's own climb
REACH_TOLERANCE = 0.1   # m
LEG_TIMEOUT = 15.0      # s per leg before moving on anyway

SEARCH_HEIGHT = 0.4     # m, where to wait for a fix: the 1.2 in tags are too small from higher
DESCENT_RATE = 0.25     # m/s, above SLOW_HEIGHT
SLOW_HEIGHT = 0.3       # m, below this descend at FINAL_DESCENT_RATE (both drifts in
                        #   logs 76/77 started around 0.3-0.4 m, coming down at 0.25 m/s)
FINAL_DESCENT_RATE = 0.1  # m/s
LEAD_TIME = 1.0         # s, the setpoint may lead the drone down by rate x this. PX4 trails a
                        #   moving position setpoint by about rate / MPC_Z_P (1.0)
CLIMB_RATE = 0.05       # m/s, climb while well off centre, to widen the camera's view
MAX_XY_SPEED = 0.09     # m/s, setpoint slew toward the platform centre
# Only descend (and cut) while this close to the platform centre. The camera
# sees less the lower it is (about +-0.64 x its height across the narrow side
# of the image), so the tolerance shrinks with height: ALIGN_RATIO x height,
# between ALIGN_MIN and ALIGN_TOLERANCE. More than twice off: climb.
ALIGN_TOLERANCE = 0.09  # m
ALIGN_RATIO = 0.4
ALIGN_MIN = 0.05        # m
FRESH_AGE = 0.5         # s, an older fix doesn't count as seeing the platform (the bags had
                        #   5-13 gaps over 0.2 s per landing at 20-25 fixes/s)
LOST_TIME = 1.0         # s without a fix before going back up to SEARCH_HEIGHT; shorter: hold
BLIND_HEIGHT = 0.05     # m, below this finish on the last fix: under 5 cm the camera misses
                        #   the tags in 25-55% of 0.1 s windows, under 2 cm in nearly all
CUT_HEIGHT = 0.05       # m above the docked height at which the motors are cut. Ground effect
                        #   holds the drone 2-5 cm up for seconds, and it drifts off meanwhile
SINK = 0.1              # m, how far below the docked height the setpoint may go (ground effect)
LAND_TIMEOUT = 55.0     # s, PX4 land in place (COMMAND_ELAND) if not down by then
RATE = 10.0             # Hz


class CubeMission(Node):

    def __init__(self):
        super().__init__('cube_mission')
        self.command_pub = self.create_publisher(String, '/gcs/drone_1/command', 10)
        self.control_pub = self.create_publisher(PoseStamped, '/gcs/drone_1/control', 10)
        self.create_subscription(String, '/drone_1/state', self.on_state, 10)
        # Position is published best-effort: a reliable subscription never matches it.
        self.create_subscription(Vector3, '/drone_1/position', self.on_position,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/gcs/vision/drone_1/platform',
                                 self.on_platform, 10)
        self.state = None
        self.position = None
        self.platform = None        # platform centre (N, E) from the last tag fix
        self.platform_time = None   # time.monotonic() of that fix

    def on_state(self, msg):
        self.state = msg.data

    def on_position(self, msg):
        self.position = (msg.x, msg.y, msg.z)

    def on_platform(self, msg):
        self.platform = (msg.pose.position.x, msg.pose.position.y)
        self.platform_time = time.monotonic()

    def send_command(self, command):
        self.command_pub.publish(String(data=command))
        self.get_logger().info(f'Sent {command}')

    def send_setpoint(self, x, y, z):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'px4_local_ned'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(x), float(y), float(z)
        msg.pose.orientation.w = 1.0    # yaw = 0 (North)
        self.control_pub.publish(msg)

    def step(self):
        """Process callbacks for one control period. spin_once returns after
        each message, and position arrives at 50 Hz."""
        end = time.monotonic() + 1.0 / RATE
        while (left := end - time.monotonic()) > 0:
            rclpy.spin_once(self, timeout_sec=left)

    def wait_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            self.step()
            if condition():
                return True
        return False

    def fly(self, target, duration, stop_when_reached=True):
        """Stream target for up to duration s. False if the drone left 'mission'."""
        end = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < end:
            self.send_setpoint(*target)
            self.step()
            if self.state != 'mission':
                return False
            if stop_when_reached and math.dist(self.position, target) < REACH_TOLERANCE:
                return True
        return True

    def land(self, hx, hy, hz):
        """Tag-guided descent onto the platform, then cut the motors.
        False if the drone left 'mission'."""
        log = self.get_logger()
        sp = [hx, hy, hz + FLY_HEIGHT]
        start = last = time.monotonic()
        while rclpy.ok() and last - start < LAND_TIMEOUT:
            now = time.monotonic()
            dt, last = now - last, now
            x, y, z = self.position
            height = z - hz
            fresh = self.platform_time is not None and now - self.platform_time < FRESH_AGE

            if self.platform is not None:
                # Steer over the platform centre (the last one seen, if out of view).
                px, py = self.platform
                dx, dy = px - sp[0], py - sp[1]
                k = min(1.0, MAX_XY_SPEED * dt / max(math.hypot(dx, dy), 1e-9))
                sp[0] += k * dx
                sp[1] += k * dy
                error = math.hypot(x - px, y - py)

            if fresh or (self.platform is not None and height < BLIND_HEIGHT):
                tol = max(ALIGN_MIN, min(ALIGN_TOLERANCE, ALIGN_RATIO * height))
                if height < CUT_HEIGHT and error < tol:
                    log.info(f'{height:.3f} m above docked, {error:.3f} m off centre: '
                             'cutting the motors')
                    for _ in range(3):
                        self.send_command('COMMAND_KILL')
                        time.sleep(0.1)
                    return True
                if error < tol:
                    # Descend. The lead limit makes the switch to the slow rate
                    # take effect: otherwise the setpoint stays 25 cm ahead and
                    # the drone keeps coming down fast.
                    rate = DESCENT_RATE if height > SLOW_HEIGHT else FINAL_DESCENT_RATE
                    sp[2] = max(sp[2] - rate * dt, z - rate * LEAD_TIME, hz - SINK)
                elif error > 2 * tol:
                    # Drifting off: climb to keep the platform in view while
                    # the drone re-centres, instead of losing it low down.
                    climb = min(max(sp[2], z) + CLIMB_RATE * dt, hz + SEARCH_HEIGHT)
                    sp[2] = max(sp[2], climb)
                log.info(f'{"tags" if fresh else "blind"}: height {height:.3f} m, '
                         f'off centre {error:.3f} m (tolerance {tol:.3f})',
                         throttle_duration_sec=1.0)
            elif self.platform_time is not None and now - self.platform_time < LOST_TIME:
                # A short gap in the fixes: stop descending and wait.
                sp[2] = max(sp[2], z)
            else:
                # No platform in view: go to SEARCH_HEIGHT (down, or back up if
                # the fix was lost lower) and wait for one.
                step = DESCENT_RATE * dt
                sp[2] += max(-step, min(step, hz + SEARCH_HEIGHT - sp[2]))
                log.info(f'No platform fix, height {height:.2f} m: looking',
                         throttle_duration_sec=1.0)

            self.send_setpoint(*sp)
            self.step()
            if self.state != 'mission':
                return False

        log.warning(f'Not down on the platform after {LAND_TIMEOUT:.0f} s: PX4 land in place')
        self.send_command('COMMAND_ELAND')
        return True

    def run(self):
        log = self.get_logger()
        if not self.wait_until(lambda: self.position is not None, 5.0):
            log.error('No /drone_1/position. Aborted.')
            return
        hx, hy, hz = self.position
        home = (hx, hy, hz + FLY_HEIGHT)
        out = (hx + OUT_DISTANCE, hy, hz + FLY_HEIGHT)
        log.info(f'Launch point N={hx:.2f} E={hy:.2f} U={hz:.2f}')

        self.send_command('COMMAND_ARM')
        if not self.wait_until(lambda: self.state == 'armed', 10.0):
            log.error('ARM timeout. Aborted.')
            return

        self.send_command('COMMAND_MISSION_START')
        if not self.wait_until(lambda: self.state == 'mission', 5.0):
            log.error(f'MISSION_START refused, state: {self.state}. Aborted.')
            return

        steps = [
            ('Takeoff', home, TAKEOFF_WAIT, False),
            (f'Out {OUT_DISTANCE:.1f} m in +X', out, LEG_TIMEOUT, True),
            ('Back over the platform', home, LEG_TIMEOUT, True),
        ]
        for name, target, duration, stop_when_reached in steps:
            log.info(name)
            if not self.fly(target, duration, stop_when_reached):
                log.error(f'Drone left mission state: {self.state}. Aborted.')
                return

        log.info('Landing on the platform')
        if not self.land(hx, hy, hz):
            log.error(f'Drone left mission state: {self.state}. Aborted.')


def main():
    # No rclpy signal handler: it would shut down the context on Ctrl-C
    # before the disarm command is published.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CubeMission()
    try:
        node.run()
    except KeyboardInterrupt:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # don't let a second Ctrl-C cut it short
        node.get_logger().warning('Ctrl-C: sending COMMAND_DISARM')
        for _ in range(3):
            node.command_pub.publish(String(data='COMMAND_DISARM'))
            time.sleep(0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
