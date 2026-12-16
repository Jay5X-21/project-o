"""Drone helpers shared by the coordinator and the simulator.

Everything except the MAVROS service helpers at the bottom is plain math with no ROS, so
it can be tested on its own.

Frames
------
mission  x forward into the search field, y right, z up from a drone's start point.
local    a drone's PX4 local frame as North, East, Up (the child firmware's convention).
ENU      MAVROS: x East, y North, z Up; yaw counter-clockwise from East.
Headings are radians clockwise from North (PX4 NED yaw).
"""

import math
import time

from mavros_msgs.srv import CommandBool, CommandLong, SetMode

from opossum_gcs.geometry import quaternion_to_yaw, wrap_angle, yaw_to_quaternion

# What `from opossum_gcs.drone_utils import *` brings in.
__all__ = ['MissionFrame', 'distance', 'step_toward', 'search_route', 'square_spiral', 'enu_to_local',
           'local_to_enu', 'heading_from_enu', 'enu_orientation', 'retry', 'call_parent', 'parent_set_mode',
           'parent_arm', 'parent_force_disarm']


class MissionFrame:
    """Maps one drone's mission frame to its PX4 local frame (North, East, Up).

    Mission frame: origin at the drone's start point, x forward into the field,
    y to the right, z up from the start height.
    """

    def __init__(self, start, heading):
        self.north, self.east, self.up = start

        # heading: direction of x, in radians clockwise from North.
        self.heading = heading
        self.cos = math.cos(heading)
        self.sin = math.sin(heading)

    def to_local(self, point):
        x, y, z = point

        return (self.north + x * self.cos - y * self.sin,
                self.east + x * self.sin + y * self.cos,
                self.up + z)

    def to_mission(self, local):
        north = local[0] - self.north
        east = local[1] - self.east

        return (north * self.cos + east * self.sin,
                -north * self.sin + east * self.cos,
                local[2] - self.up)


def distance(a, b):
    return math.sqrt(sum((p - q) ** 2 for p, q in zip(a, b)))


# PX4 flies to a far setpoint at full speed, so setpoints stay at most `limit` metres ahead.
def step_toward(position, goal, limit):
    length = distance(position, goal)

    if length <= limit:
        return tuple(goal)

    scale = limit / length

    return tuple(p + (g - p) * scale for p, g in zip(position, goal))


def search_route(area, side, height, lane_spacing, lane_gap):
    """Search route for one half of the field, in the mission frame.

    Fly out sideways to the outer lane, then sweep forward and back, stepping toward the
    middle. The innermost lane stays lane_gap / 2 from the middle, so the two halves never
    come closer than lane_gap.

    area: (forward_min, forward_max, right_min, right_max); side: -1 = left half, +1 = right half.
    Returns (outbound, sweep) waypoint lists.
    """
    x_min, x_max, y_min, y_max = area
    middle = (y_min + y_max) / 2.0

    if side < 0:
        outer = y_min + lane_spacing / 2.0
        inner = middle - lane_gap / 2.0
    else:
        outer = y_max - lane_spacing / 2.0
        inner = middle + lane_gap / 2.0

    # Lanes from the outside in. The last one sits at `inner`, never past it.
    toward_middle = -side
    lanes = []
    y = outer

    while (inner - y) * toward_middle > 0.1:
        lanes.append(y)
        y += toward_middle * lane_spacing

    lanes.append(inner)

    outbound = [(0.0, lanes[0], height)]
    sweep = []

    for i, y in enumerate(lanes):
        ends = (x_min, x_max) if i % 2 == 0 else (x_max, x_min)
        sweep += [(ends[0], y, height), (ends[1], y, height)]

    return outbound, sweep


def square_spiral(center, step, radius):
    """Points to fly through when looking for something near `center` (x, y): the centre, then
    squares of half-width step, 2 step, ... up to radius around it, each closed back on its
    first corner. Every point inside `radius` is within step / sqrt(2) of the path, so a camera
    that sees at least that far to each side misses nothing there."""
    if step <= 0 or radius < 0:
        raise ValueError('square_spiral: step > 0 and radius >= 0 needed')

    cx, cy = center
    points = [(cx, cy)]
    rings = int(math.floor(radius / step + 1e-9))

    for i in range(1, rings + 1):
        r = i * step
        corners = [(cx + r, cy - r), (cx + r, cy + r), (cx - r, cy + r), (cx - r, cy - r)]
        points += corners + [corners[0]]

    return points


# MAVROS (ENU) <-> local (North, East, Up)
def enu_to_local(x, y, z):
    return y, x, z


def local_to_enu(north, east, up):
    return east, north, up


def heading_from_enu(q):
    """Heading (clockwise from North) from a MAVROS ENU orientation quaternion."""
    return wrap_angle(math.pi / 2.0 - quaternion_to_yaw(q.x, q.y, q.z, q.w))


def enu_orientation(heading):
    """MAVROS ENU orientation quaternion (x, y, z, w) for a heading clockwise from North."""
    return yaw_to_quaternion(math.pi / 2.0 - heading)


def retry(send, done, period=1.0):
    """A check that re-sends a command every `period` seconds until done() is true.

    Both drone links can drop single messages, so one send is not enough. Call the check
    repeatedly (e.g. from a wait loop); it returns True once done.
    """
    last = None

    def check():
        nonlocal last

        if done():
            return True

        if last is None or time.monotonic() - last >= period:
            send()
            last = time.monotonic()

        return False

    return check


# MAVROS service helpers. `node` is the node that owns the clients (the coordinator:
# node.set_mode_client and node.arming_client).

# Ask MAVROS to call a parent service. The result is read back from /mavros/state, and
# callers repeat the request until it shows up there.
def call_parent(node, client, request):
    if not client.service_is_ready():
        node.get_logger().warn(f'{client.srv_name} is not available')
        return

    # call_async sends the request without blocking this thread.
    client.call_async(request)


# Switch the parent's PX4 flight mode ('OFFBOARD', 'AUTO.LAND', ...).
def parent_set_mode(node, mode):
    request = SetMode.Request()
    request.custom_mode = mode

    call_parent(node, node.set_mode_client, request)
    node.get_logger().info(f'Parent mode request: {mode}')


def parent_arm(node):
    request = CommandBool.Request()
    request.value = True

    call_parent(node, node.arming_client, request)
    node.get_logger().info('Parent arm request')


# E-stop: MAV_CMD_COMPONENT_ARM_DISARM (400) with param2 = 21196 disarms even when PX4 thinks it
# is flying, so the motors stop at once. Only for a parent that is down: in the air it falls.
# Needs node.command_client on <mavros>/cmd/command.
def parent_force_disarm(node):
    request = CommandLong.Request()
    request.command = 400
    request.param1 = 0.0
    request.param2 = 21196.0

    call_parent(node, node.command_client, request)
    node.get_logger().warn('Parent force-disarm (e-stop) request')
