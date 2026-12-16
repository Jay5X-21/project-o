#!/usr/bin/env python3
"""Fly the parent through MAVROS: take off, trace the edges of a cube, land.

    ros2 run parent_slam cube_flight --dry-run    # print the plan from where it sits, don't fly
    ros2 run parent_slam cube_flight              # 1 m cube, bottom at 1.5 m, all 12 edges
    ros2 run parent_slam cube_flight --size 1.0 --bottom 1.5 --speed 0.35 --side left --route loop

The parent's version of the old reciever/cube_mission.py (git history, before 2026-12-04),
which flew the child through child_link. This one talks to PX4 through MAVROS on the Jetson.

The cube stands on the takeoff spot: one bottom corner straight above it at --bottom m, and
it extends forward and to the right (--side left: left) of where the drone faces at takeoff.
The drone keeps that heading throughout. Routes (cube.py): `edges` flies all 12 edges in 16
legs (4 twice); `loop` is the old script's loop through the 8 corners (8 of the 12 edges).

  1. Waits for MAVROS and a position; refuses if the drone is already armed.
  2. Prints the plan and waits for Enter (--yes skips that).
  3. Streams a setpoint where the drone sits, switches to OFFBOARD and arms.
  4. Climbs straight up to the first corner, then flies each edge in a straight line at
     --speed. A leg ends when the drone is within --tolerance of its corner; it waits
     --pause s there.
  5. Back at the first corner, AUTO.LAND: it lands on the takeoff spot.

Safety
  - You take over (QGC or RC switches it out of OFFBOARD): the script stops sending and
    exits. It never fights a mode change.
  - Position older than 0.5 s, the drone further than --fence m outside the cube, or a
    corner not reached in time: AUTO.LAND where it is.
  - Ctrl-C: AUTO.LAND where it is.
  - If this script dies, PX4's offboard-loss failsafe takes over (COM_OBL_RC_ACT).

MAVROS in --mavros (/mavros, as `ros2 run mavros mavros_node` on our Jetson; '' = the root):
    in:  <ns>/state, <ns>/local_position/pose     out: <ns>/setpoint_position/local
    services: <ns>/set_mode, <ns>/cmd/arming
"""

import argparse
import math
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from opossum_gcs.geometry import quaternion_to_yaw, wrap_angle, yaw_to_quaternion
from parent_slam.cube import carrot, cube_corners, to_local

RATE = 20.0                 # Hz, setpoint stream
POSE_TIMEOUT = 0.5          # s


class Abort(Exception):
    """Stop the flight. land: switch to AUTO.LAND (False when someone else took over)."""

    def __init__(self, reason, land):
        super().__init__(reason)
        self.land = land


class CubeFlight(Node):

    def __init__(self, mavros, name='cube_flight'):
        super().__init__(name)
        ns = mavros.rstrip('/')
        self.setpoint_pub = self.create_publisher(PoseStamped, f'{ns}/setpoint_position/local', 10)
        self.create_subscription(State, f'{ns}/state', self.on_state, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, f'{ns}/local_position/pose', self.on_pose, qos_profile_sensor_data)
        self.mode_client = self.create_client(SetMode, f'{ns}/set_mode')
        self.arm_client = self.create_client(CommandBool, f'{ns}/cmd/arming')
        self.state = None
        self.position = None        # local (North, East, Up)
        self.heading = None         # clockwise from North
        self.pose_time = -1e9
        self.target = None          # (North, East, Up, heading) streamed while not None
        self.create_timer(1.0 / RATE, self.stream)

    # ---------------------------------------------------------------- MAVROS

    def on_state(self, msg):
        self.state = msg

    def on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.position = (p.y, p.x, p.z)                                   # ENU -> N, E, Up
        self.heading = wrap_angle(math.pi / 2 - quaternion_to_yaw(q.x, q.y, q.z, q.w))
        self.pose_time = time.monotonic()

    def stream(self):
        target = self.target
        if target is None:
            return
        north, east, up, heading = target
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(east), float(north), float(up)
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = yaw_to_quaternion(math.pi / 2 - heading)    # heading -> ENU yaw
        self.setpoint_pub.publish(msg)

    def fresh(self):
        return time.monotonic() - self.pose_time < POSE_TIMEOUT

    def armed(self):
        return self.state is not None and self.state.armed

    def mode(self):
        return self.state.mode if self.state is not None else ''

    def call(self, client, request, timeout=2.0):
        """A service call from the main thread (the executor spins in another)."""
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().warn(f'{client.srv_name} not available')
            return None
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        return future.result() if future.done() else None

    def set_mode(self, mode):
        self.get_logger().info(f'Requesting {mode}')
        return self.call(self.mode_client, SetMode.Request(custom_mode=mode))

    def arm(self):
        self.get_logger().info('Requesting arm')
        return self.call(self.arm_client, CommandBool.Request(value=True))


# -------------------------------------------------------------------- flight

def wait(seconds, check=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if check is not None:
            check()
        time.sleep(1.0 / RATE)


def until(done, timeout, step=None, period=1.0):
    """Call step() every `period` s until done() or timeout. Returns done()."""
    end, last = time.monotonic() + timeout, -1e9
    while time.monotonic() < end:
        if done():
            return True
        if step is not None and time.monotonic() - last >= period:
            last = time.monotonic()
            step()
        time.sleep(0.05)
    return done()


class Flight:

    def __init__(self, node, args):
        self.node, self.args = node, args
        self.log = node.get_logger()
        self.home = self.heading = self.corners = None
        self.flying = False         # we put it in OFFBOARD and armed it

    def plan(self, home, heading):
        a = self.args
        self.home, self.heading = home, heading
        offsets = cube_corners(a.size, a.bottom, a.side, a.route)
        self.corners = [to_local(o, home, heading) for o in offsets]
        legs = sum(math.dist(p, q) for p, q in zip(self.corners, self.corners[1:]))
        seconds = (a.bottom + legs) / a.speed + a.pause * (len(self.corners) - 1) + 10.0
        lines = [f'{a.size:.2f} m cube, bottom at {a.bottom:.2f} m, to the {a.side} of the nose, '
                 f'route {a.route}: {len(self.corners) - 1} legs, {legs:.1f} m at {a.speed:.2f} m/s, '
                 f'about {seconds:.0f} s in the air.',
                 f'Takeoff spot N {home[0]:.2f} E {home[1]:.2f} Up {home[2]:.2f}, '
                 f'heading {math.degrees(heading):.0f} deg. Corners (local N, E, Up):']
        for i, ((f, r, u), (n, e, up)) in enumerate(zip(offsets, self.corners)):
            lines.append(f'  {i:2d}  fwd {f:+.2f} right {r:+.2f} up {u:.2f}   ->  N {n:+.2f} E {e:+.2f} Up {up:.2f}')
        return '\n'.join(lines)

    # Checked many times a second while flying.
    def check(self):
        node, a = self.node, self.args
        if not node.armed():
            raise Abort('the drone disarmed', land=False)
        if node.mode() != 'OFFBOARD':
            raise Abort(f'mode is now {node.mode()}: someone took over, the flight is yours', land=False)
        if not node.fresh():
            raise Abort('position is stale', land=True)
        n, e, up = node.position
        f = (n - self.home[0]) * math.cos(self.heading) + (e - self.home[1]) * math.sin(self.heading)
        r = -(n - self.home[0]) * math.sin(self.heading) + (e - self.home[1]) * math.cos(self.heading)
        r = r if a.side == 'right' else -r
        out = max(-f, f - a.size, -r, r - a.size, up - self.home[2] - (a.bottom + a.size), 0.0)
        if out > a.fence:
            raise Abort(f'{out:.2f} m outside the cube (fence {a.fence:.2f} m)', land=True)

    def take_off(self):
        node, a = self.node, self.args
        node.target = (*self.home, self.heading)       # where it sits: PX4 wants a stream first
        wait(1.5)

        def step():
            if node.mode() != 'OFFBOARD':
                node.set_mode('OFFBOARD')
            elif not node.armed():
                node.arm()
        if not until(lambda: node.mode() == 'OFFBOARD' and node.armed(), 10.0, step):
            node.target = None
            raise Abort(f'PX4 did not go into OFFBOARD and arm (mode {node.mode()}, '
                        f'armed {node.armed()}): QGC shows why', land=False)
        self.flying = True
        self.log.info('Armed in OFFBOARD: climbing')
        self.fly_to(self.corners[0], 'first corner')

    def fly_to(self, goal, label):
        """Move the setpoint along a straight line to goal at --speed, then wait for the drone."""
        node, a = self.node, self.args
        start = node.target[:3]
        length = math.dist(start, goal)
        t0 = time.monotonic()
        deadline = t0 + length / a.speed + a.leg_timeout
        while True:
            self.check()
            travelled = a.speed * (time.monotonic() - t0)
            node.target = (*carrot(start, goal, travelled), self.heading)
            off = math.dist(node.position, goal)
            if travelled >= length and off <= a.tolerance:
                break
            if time.monotonic() > deadline:
                raise Abort(f'{label} not reached in time ({off:.2f} m off)', land=True)
            time.sleep(1.0 / RATE)
        self.log.info(f'{label}: reached, {100 * off:.0f} cm off')
        wait(a.pause, self.check)

    def trace(self):
        legs = len(self.corners) - 1
        for i, corner in enumerate(self.corners[1:], 1):
            self.fly_to(corner, f'corner {i}/{legs}')

    def land(self, reason):
        node = self.node
        self.log.warn(f'Landing: {reason}')
        if node.position is not None and node.fresh():
            node.target = (*node.position, self.heading)   # hold here until PX4 switches
        ok = until(lambda: node.mode() == 'AUTO.LAND' or not node.armed(), 10.0,
                   lambda: node.set_mode('AUTO.LAND'))
        node.target = None
        if not ok:
            self.log.error(f'PX4 did not switch to AUTO.LAND (mode {node.mode()}): land it from QGC')
            return
        last = 0.0
        while node.armed():
            if time.monotonic() - last > 2.0 and node.position is not None:
                self.log.info(f'Landing, {node.position[2] - self.home[2]:.2f} m up')
                last = time.monotonic()
            if node.mode() != 'AUTO.LAND':
                self.log.warn(f'Mode is now {node.mode()}: the landing is yours')
                return
            time.sleep(0.2)
        self.log.info('Landed and disarmed')


def main():
    ap = argparse.ArgumentParser(description='Parent: take off, trace a cube, land (MAVROS offboard).')
    ap.add_argument('--size', type=float, default=1.0, help='cube side, m (default %(default)s)')
    ap.add_argument('--bottom', type=float, default=1.5, help='height of the bottom face, m (default %(default)s)')
    ap.add_argument('--speed', type=float, default=0.35, help='along each edge, m/s (default %(default)s)')
    ap.add_argument('--side', choices=('right', 'left'), default='right', help='cube to the right or left of the nose')
    ap.add_argument('--route', choices=('edges', 'loop'), default='edges',
                    help='edges: all 12 edges; loop: the old script\'s 8-corner loop')
    ap.add_argument('--pause', type=float, default=1.0, help='s at each corner (default %(default)s)')
    ap.add_argument('--tolerance', type=float, default=0.15, help='corner reached within this, m')
    ap.add_argument('--leg-timeout', type=float, default=15.0, help='s past the planned leg time before landing')
    ap.add_argument('--fence', type=float, default=1.0, help='m outside the cube before landing')
    ap.add_argument('--mavros', default='/mavros', help="MAVROS namespace (default /mavros, '' = root)")
    ap.add_argument('--yes', action='store_true', help='take off without waiting for Enter')
    ap.add_argument('--dry-run', action='store_true', help='print the plan and exit')
    args, ros_args = ap.parse_known_args()
    if args.size <= 0 or args.speed <= 0 or args.bottom < 0.5:
        ap.error('--size and --speed must be positive, --bottom at least 0.5 m')

    # Our own Ctrl-C handling: ROS must stay up to switch PX4 to AUTO.LAND.
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=[sys.argv[0]] + ros_args, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init(args=[sys.argv[0]] + ros_args)
    node = CubeFlight(args.mavros)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    log = node.get_logger()
    flight = Flight(node, args)
    code = 0

    try:
        if not until(lambda: node.state is not None and node.state.connected and node.fresh(), 10.0):
            if not args.dry_run:
                log.error(f'No MAVROS state and position on {args.mavros or ""}/state and '
                          f'{args.mavros or ""}/local_position/pose: is MAVROS running?')
                return 1
            log.warn('No MAVROS: planning from N 0, E 0, Up 0, heading North')
            print(flight.plan((0.0, 0.0, 0.0), 0.0))
            return 0
        if node.armed() and not args.dry_run:
            log.error('The drone is already armed: land and disarm it first')
            return 1

        print(flight.plan(node.position, node.heading))
        if args.dry_run:
            return 0
        if not args.yes:
            if not sys.stdin.isatty():
                log.error('No terminal to confirm in: add --yes')
                return 1
            input('Clear around the drone, QGC watching? Enter to take off, Ctrl-C to cancel: ')
            if node.armed() or not node.fresh():
                log.error('Armed or lost position while waiting: not taking off')
                return 1

        flight.take_off()
        flight.trace()
        flight.land('cube done')
    except Abort as e:
        code = 1
        # Land if it is ours to land: flying, or armed in OFFBOARD after all (a late arm).
        if (e.land and flight.flying) or (node.armed() and node.mode() == 'OFFBOARD'):
            flight.land(str(e))
        else:
            node.target = None
            log.error(f'Stopped: {e}')
    except KeyboardInterrupt:
        code = 1
        if flight.flying and node.armed() and node.mode() == 'OFFBOARD':
            try:
                flight.land('Ctrl-C')
            except KeyboardInterrupt:
                node.target = None
                log.error('Second Ctrl-C: stopped sending; PX4 failsafe takes over')
        else:
            node.target = None
            log.warn('Cancelled')
    finally:
        node.target = None
        # Stop the spin thread before tearing ROS down: shutting down under a spinning
        # executor aborts the process ("terminate called without an active exception").
        executor.shutdown()
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
