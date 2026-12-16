#!/usr/bin/env python3
"""Parent-only grid search test through MAVROS: take off to 3 m, fly a 30 x 30 ft lawnmower,
come back over the takeoff spot and land.

    ros2 run parent_slam grid_flight --dry-run    # print the plan from where it sits, don't fly
    ros2 run parent_slam grid_flight              # 3 m, 30 x 30 ft to the right of the nose
    ros2 run parent_slam grid_flight --height 3.0 --size-ft 30 --spacing 2.0 --speed 0.5 --side left

With parent_slam running, the flight gives its own mosaic and debug log on the Jetson
(~/opossum_mosaics, ~/opossum_logs): arming starts them, the disarm after landing saves them.

The square starts at the takeoff spot and extends forward and to the right (--side left: left)
of where the drone faces at takeoff; the drone keeps that heading throughout. PX4 often resets
its heading estimate early in the climb (in-flight compass alignment, or OpenVINS taking over):
the same physical heading then has a different number. So the climb follows PX4's heading
instead of holding the number read on the ground, and the grid is laid out at the top, from
where the nose points there (logged as "Grid laid out in the air"). Lanes run forward
and back, evenly spaced and at most --spacing apart (30 ft at 2.0 m: 6 lanes 1.83 m apart; the
RealSense infrared camera sees about 4-5 m across from 3 m, so neighbouring lanes overlap by
more than half for the SLAM).

  1. Waits for MAVROS and a position; refuses if the drone is already armed.
  2. Prints the plan and waits for Enter (--yes skips that).
  3. Streams a setpoint where the drone sits, switches to OFFBOARD and arms.
  4. Climbs straight up to --height (yaw following PX4's estimate), hovers SETTLE s, lays the
     grid out from there, flies each lane at --speed, then back over the takeoff spot.
  5. AUTO.LAND there. PX4 disarms by itself a moment after touchdown; if it is still armed
     --disarm-wait s after PX4 reports it on the ground, it is force-disarmed (e-stop:
     MAV_CMD_COMPONENT_ARM_DISARM, 21196). Never in the air.

Safety (as cube_flight)
  - You take over (QGC or RC switches it out of OFFBOARD): the script stops sending and exits.
  - Position older than 0.5 s, the drone further than --fence m outside the square (or above
    --height + --fence), or a waypoint not reached in time: AUTO.LAND where it is.
  - Ctrl-C: AUTO.LAND where it is.
  - If this script dies, PX4's offboard-loss failsafe takes over (COM_OBL_RC_ACT).

MAVROS in --mavros (/mavros, as `ros2 run mavros mavros_node` on our Jetson; '' = the root):
    in:  <ns>/state, <ns>/extended_state, <ns>/local_position/pose
    out: <ns>/setpoint_position/local
    services: <ns>/set_mode, <ns>/cmd/arming, <ns>/cmd/command (the e-stop)
"""

import argparse
import math
import sys
import threading
import time

import rclpy
from mavros_msgs.msg import ExtendedState
from mavros_msgs.srv import CommandLong
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data

from parent_slam.cube import to_local
from parent_slam.cube_flight import RATE, Abort, CubeFlight, Flight, until
from parent_slam.grid_plan import FEET, grid_waypoints, route_length


class GridNode(CubeFlight):
    """cube_flight's MAVROS node, plus PX4's landed state and the force-disarm command."""

    def __init__(self, mavros):
        super().__init__(mavros, name='grid_flight')
        ns = mavros.rstrip('/')
        self.landed_state = None
        self.landed_time = -1e9
        self.create_subscription(ExtendedState, f'{ns}/extended_state', self.on_extended_state, qos_profile_sensor_data)
        self.command_client = self.create_client(CommandLong, f'{ns}/cmd/command')

    def on_extended_state(self, msg):
        self.landed_state = msg.landed_state
        self.landed_time = time.monotonic()

    def on_ground(self, home_up, tolerance=0.3):
        """PX4's land detector says it is down; without /extended_state, it is within
        `tolerance` of the height it took off from."""
        if time.monotonic() - self.landed_time < 3.0:
            return self.landed_state == ExtendedState.LANDED_STATE_ON_GROUND
        return self.position is not None and self.position[2] - home_up <= tolerance

    def force_disarm(self):
        self.get_logger().warn('E-STOP: force disarm (MAV_CMD_COMPONENT_ARM_DISARM, 21196)')
        return self.call(self.command_client, CommandLong.Request(command=400, param1=0.0, param2=21196.0))


SETTLE = 3.0        # s hovering at the top before the grid is laid out


class GridFlight(Flight):
    follow_heading = False      # climb: the yaw setpoint follows PX4's heading estimate

    def plan(self, home, heading):
        a = self.args
        self.home, self.heading = home, heading
        offsets = grid_waypoints(a.size, a.height, a.spacing, a.side)
        self.corners = [to_local(o, home, heading) for o in offsets]
        lanes = sum(1 for p, q in zip(offsets, offsets[1:]) if p[1] == q[1] and p[0] != q[0])
        gap = a.size / max(lanes - 1, 1)
        legs = route_length(self.corners)
        seconds = (a.height + legs) / a.speed + a.pause * (len(self.corners) - 2) + 15.0
        lines = [f'{a.size:.2f} m ({a.size / FEET:.0f} ft) square at {a.height:.1f} m, to the {a.side} of the nose: '
                 f'{lanes} lanes {gap:.2f} m apart, {legs:.1f} m at {a.speed:.2f} m/s, about {seconds / 60:.1f} min in the air.',
                 f'Takeoff spot N {home[0]:.2f} E {home[1]:.2f} Up {home[2]:.2f}, '
                 f'heading {math.degrees(heading):.0f} deg. Waypoints (local N, E, Up):']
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
        if self.follow_heading:
            self.heading = node.heading     # fly_to sends self.heading as the yaw right after this
        n, e, up = node.position
        f = (n - self.home[0]) * math.cos(self.heading) + (e - self.home[1]) * math.sin(self.heading)
        r = -(n - self.home[0]) * math.sin(self.heading) + (e - self.home[1]) * math.cos(self.heading)
        r = r if a.side == 'right' else -r
        out = max(-f, f - a.size, -r, r - a.size, up - self.home[2] - a.height, 0.0)
        if out > a.fence:
            raise Abort(f'{out:.2f} m outside the grid (fence {a.fence:.2f} m)', land=True)

    def take_off(self):
        """OFFBOARD, arm, straight up with the yaw following PX4's heading (a heading reset in the
        climb then doesn't turn the drone), hover, then lay the grid out from up there."""
        node = self.node
        ground = self.heading
        self.follow_heading = True
        try:
            super().take_off()
            end = time.monotonic() + SETTLE
            while time.monotonic() < end:
                self.check()
                node.target = (*self.corners[0], self.heading)
                time.sleep(1.0 / RATE)
        finally:
            self.follow_heading = False
        n, e, _ = node.position
        turn = math.degrees(math.atan2(math.sin(node.heading - ground), math.cos(node.heading - ground)))
        text = self.plan((n, e, self.home[2]), node.heading)
        node.target = (*self.corners[0], self.heading)
        self.log.info(f'Grid laid out in the air: PX4 heading {math.degrees(node.heading):.0f} deg, '
                      f'{turn:+.0f} deg from the ground reading (its estimate, the drone did not turn)\n{text}')

    def trace(self):
        legs = len(self.corners) - 1
        for i, corner in enumerate(self.corners[1:], 1):
            self.fly_to(corner, 'back over the takeoff spot' if i == legs else f'waypoint {i}/{legs - 1}')

    def land(self, reason):
        """AUTO.LAND, then make sure it ends disarmed: force-disarm once it is down."""
        node, a = self.node, self.args
        self.log.warn(f'Landing: {reason}')
        if node.position is not None and node.fresh():
            node.target = (*node.position, self.heading)   # hold here until PX4 switches
        ok = until(lambda: node.mode() == 'AUTO.LAND' or not node.armed(), 10.0,
                   lambda: node.set_mode('AUTO.LAND'))
        node.target = None
        if not ok:
            self.log.error(f'PX4 did not switch to AUTO.LAND (mode {node.mode()}): land it from QGC')
            return
        home_up = self.home[2] if self.home is not None else 0.0
        last, down_since = 0.0, None
        while node.armed():
            if node.mode() != 'AUTO.LAND':
                self.log.warn(f'Mode is now {node.mode()}: the landing is yours')
                return
            if node.on_ground(home_up):
                down_since = down_since or time.monotonic()
                if a.disarm_wait >= 0 and time.monotonic() - down_since >= a.disarm_wait:
                    node.force_disarm()
                    until(lambda: not node.armed(), 2.0)
                    continue
            else:
                down_since = None
            if time.monotonic() - last > 2.0 and node.position is not None:
                self.log.info(f'Landing, {node.position[2] - home_up:.2f} m up'
                              + (', on the ground' if down_since else ''))
                last = time.monotonic()
            time.sleep(0.2)
        self.log.info('Landed and disarmed')


def main():
    ap = argparse.ArgumentParser(description='Parent: take off, fly a lawnmower grid, come back and land (MAVROS offboard).')
    ap.add_argument('--height', type=float, default=3.0, help='flying height above the takeoff spot, m (default %(default)s)')
    ap.add_argument('--size-ft', type=float, default=30.0, help='side of the square, feet (default %(default)s)')
    ap.add_argument('--spacing', type=float, default=2.0, help='largest gap between lanes, m (default %(default)s)')
    ap.add_argument('--speed', type=float, default=0.5, help='along each lane, m/s (default %(default)s)')
    ap.add_argument('--side', choices=('right', 'left'), default='right', help='square to the right or left of the nose')
    ap.add_argument('--pause', type=float, default=0.0, help='s at each lane end (default %(default)s)')
    ap.add_argument('--tolerance', type=float, default=0.3, help='waypoint reached within this, m')
    ap.add_argument('--leg-timeout', type=float, default=20.0, help='s past the planned leg time before landing')
    ap.add_argument('--fence', type=float, default=1.5, help='m outside the square before landing')
    ap.add_argument('--disarm-wait', type=float, default=5.0,
                    help='s on the ground still armed before the force disarm; negative: never (default %(default)s)')
    ap.add_argument('--mavros', default='/mavros', help="MAVROS namespace (default /mavros, '' = root)")
    ap.add_argument('--yes', action='store_true', help='take off without waiting for Enter')
    ap.add_argument('--dry-run', action='store_true', help='print the plan and exit')
    args, ros_args = ap.parse_known_args()
    args.size = args.size_ft * FEET
    if args.size <= 0 or args.speed <= 0 or args.spacing <= 0 or args.height < 1.0:
        ap.error('--size-ft, --spacing and --speed must be positive, --height at least 1 m')
    if args.speed > 1.5:
        ap.error('--speed: at most 1.5 m/s')

    # Our own Ctrl-C handling: ROS must stay up to switch PX4 to AUTO.LAND.
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=[sys.argv[0]] + ros_args, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init(args=[sys.argv[0]] + ros_args)
    node = GridNode(args.mavros)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    log = node.get_logger()
    flight = GridFlight(node, args)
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
            input('Clear around the drone, QGC watching, parent_slam running? Enter to take off, Ctrl-C to cancel: ')
            if node.armed() or not node.fresh():
                log.error('Armed or lost position while waiting: not taking off')
                return 1

        flight.take_off()
        flight.trace()
        flight.land('grid done, back over the takeoff spot')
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
