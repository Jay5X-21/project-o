"""Stick maths for child_teleop. No ROS here, so it can be tested on its own.

Positions are in the child's PX4 local frame as North, East, Up: what the firmware
publishes on /<drone>/position and takes on /gcs/<drone>/control. Headings are radians
clockwise from North (PX4 yaw).
"""

import math
from dataclasses import dataclass


@dataclass
class Limits:
    home: tuple            # (North, East) of the takeoff spot
    speed: float           # m/s horizontal at full stick
    climb_rate: float      # m/s at full stick
    yaw_rate: float        # rad/s at full stick
    max_lead: float        # m the setpoint may run ahead of the drone
    max_distance: float    # m from home, horizontal
    min_height: float      # local Up (m)
    max_height: float


def deadzone(value, width):
    """Stick value with the centre `width` cut out, rescaled so full deflection is still 1."""
    value = max(-1.0, min(1.0, value))

    if abs(value) <= width:
        return 0.0

    return math.copysign((abs(value) - width) / (1.0 - width), value)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw):
    """Quaternion (x, y, z, w) for a rotation of `yaw` about z. The firmware takes yaw back out with atan2."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def distance(a, b):
    return math.sqrt(sum((p - q) ** 2 for p, q in zip(a, b)))


def step_toward(start, goal, limit):
    """goal, or the point `limit` from start on the way to it."""
    length = distance(start, goal)

    if length <= limit:
        return tuple(goal)

    scale = limit / length

    return tuple(s + (g - s) * scale for s, g in zip(start, goal))


def clamp_setpoint(point, limits):
    """Keep a setpoint inside the fence: max_distance from home, min_height to max_height."""
    north, east, up = point
    home_north, home_east = limits.home
    d_north, d_east = north - home_north, east - home_east
    away = math.hypot(d_north, d_east)

    if away > limits.max_distance:
        scale = limits.max_distance / away
        north, east = home_north + d_north * scale, home_east + d_east * scale

    return north, east, min(max(up, limits.min_height), limits.max_height)


def move_setpoint(setpoint, heading, position, sticks, dt, limits):
    """Move the setpoint by the sticks for dt seconds.

    setpoint, position: (North, East, Up). heading: the setpoint's heading.
    sticks: (forward, right, up, yaw_right), each -1 to 1; forward and right follow the heading.
    Returns the new (setpoint, heading).
    """
    forward, right, up, yaw_right = sticks
    heading = wrap_angle(heading + yaw_right * limits.yaw_rate * dt)

    # Sticks centred: hold the setpoint, so the drone stays put.
    if forward == 0.0 and right == 0.0 and up == 0.0:
        return tuple(setpoint), heading

    c, s = math.cos(heading), math.sin(heading)
    step = limits.speed * dt
    moved = (setpoint[0] + (forward * c - right * s) * step,
             setpoint[1] + (forward * s + right * c) * step,
             setpoint[2] + up * limits.climb_rate * dt)

    # PX4 flies to a far setpoint at full speed. Stay at most max_lead ahead of the drone (or
    # no further than the setpoint already is), so letting go stops it within about max_lead.
    reach = max(limits.max_lead, distance(position, setpoint))
    moved = step_toward(position, moved, reach)

    return clamp_setpoint(moved, limits), heading
