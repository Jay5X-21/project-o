"""Stick maths for child_teleop. No ROS here, so it can be tested on its own.

Positions are in the child's PX4 local frame as North, East, Up: what child_link publishes
on /<drone>/position and takes on /gcs/<drone>/control. Velocities are North, East, Up in
m/s, plus a yaw rate, as child_link takes them on /gcs/<drone>/velocity. Headings are
radians clockwise from North (PX4 yaw); a positive yaw rate turns clockwise.
"""

import collections
import math
from dataclasses import dataclass


@dataclass
class Limits:
    home: tuple            # (North, East) of the takeoff spot
    speed: float           # m/s horizontal at full stick
    climb_rate: float      # m/s at full stick
    yaw_rate: float        # rad/s at full stick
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
    """Quaternion (x, y, z, w) for a rotation of `yaw` about z. child_link takes yaw back out with atan2."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def distance(a, b):
    return math.sqrt(sum((p - q) ** 2 for p, q in zip(a, b)))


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


def stick_velocity(sticks, heading, limits):
    """The velocity the sticks ask for: (v_north, v_east, v_up, yaw_rate).

    sticks: (forward, right, up, yaw_right), each -1 to 1; forward and right follow the
    drone's heading.
    """
    forward, right, up, yaw_right = sticks
    c, s = math.cos(heading), math.sin(heading)

    return ((forward * c - right * s) * limits.speed,
            (forward * s + right * c) * limits.speed,
            up * limits.climb_rate,
            yaw_right * limits.yaw_rate)


def fence_velocity(velocity, position, limits, stop_time=1.0):
    """The velocity, slowed down near the fence so the drone stops at it.

    Toward the horizontal fence, or the height limits, the drone may move at most at
    (distance left) / stop_time: it slows down smoothly and never gets there at speed.
    Away from them, and along them, the velocity is unchanged.
    """
    v_north, v_east, v_up, yaw_rate = velocity
    north, east, up = position
    d_north, d_east = north - limits.home[0], east - limits.home[1]
    away = math.hypot(d_north, d_east)

    if away > 1e-6:
        u_north, u_east = d_north / away, d_east / away
        outward = v_north * u_north + v_east * u_east
        allowed = max(0.0, limits.max_distance - away) / stop_time

        if outward > allowed:
            v_north -= (outward - allowed) * u_north
            v_east -= (outward - allowed) * u_east

    v_up = min(v_up, max(0.0, limits.max_height - up) / stop_time)
    v_up = max(v_up, -max(0.0, up - limits.min_height) / stop_time)

    return v_north, v_east, v_up, yaw_rate


class Speedometer:
    """The drone's speed (m/s, 3D) from its last positions, over about `window` seconds."""

    def __init__(self, window=0.3):
        self.window = window
        self.samples = collections.deque()      # (time, position)

    def add(self, time, position):
        self.samples.append((time, tuple(position)))

        while len(self.samples) > 2 and self.samples[1][0] <= time - self.window:
            self.samples.popleft()

    def speed(self, now, max_age=0.5):
        """None while it doesn't know: fewer than two positions, or none for max_age."""
        if len(self.samples) < 2 or now - self.samples[-1][0] > max_age:
            return None

        (t0, p0), (t1, p1) = self.samples[0], self.samples[-1]

        return distance(p0, p1) / (t1 - t0) if t1 > t0 else None
