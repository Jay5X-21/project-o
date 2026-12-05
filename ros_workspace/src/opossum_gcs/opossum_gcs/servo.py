"""Position-based visual servo over the docking platform (plain Python, no ROS).

The vision node reports the platform centre in the drone's local frame
(N, E, Up): the drone's own position plus what the camera sees. The servo
low-pass filters that estimate and moves the PX4 position setpoint to a point
`hover_height` above it; PX4's position controller closes the loop.

Because each fix is the drone's position plus a camera measurement, drift in
the drone's local position estimate shows up in the platform estimate as well,
so the setpoint follows the platform rather than the drift. The platform is
assumed to stay put while the servo runs (the parent is landed).
"""

import math

import numpy as np

SEARCH = 'search'   # no recent fix: hover search_height above the last known platform position
SERVO = 'servo'     # tracking the platform


def slew(current, goal, dt, max_xy_speed, max_z_speed):
    """Move `current` toward `goal`, at most max_xy_speed * dt horizontally and
    max_z_speed * dt vertically."""
    step = np.asarray(goal, dtype=float) - current
    xy = np.linalg.norm(step[:2])
    max_xy = max_xy_speed * dt
    if xy > max_xy:
        step[:2] *= max_xy / xy
    step[2] = np.clip(step[2], -max_z_speed * dt, max_z_speed * dt)
    return current + step


class PlatformServo:

    def __init__(self, hover_height=0.3, search_height=0.6, max_xy_speed=0.3,
                 max_z_speed=0.15, align_tolerance=0.08, filter_tau=0.3,
                 jump_reset=0.15, fresh_age=0.5, lost_timeout=2.0):
        self.hover_height = hover_height
        self.search_height = search_height
        self.max_xy_speed = max_xy_speed
        self.max_z_speed = max_z_speed
        self.align_tolerance = align_tolerance
        self.filter_tau = filter_tau
        self.jump_reset = jump_reset
        self.fresh_age = fresh_age
        self.lost_timeout = lost_timeout

        self.mode = SEARCH
        self.platform = None    # filtered platform centre (N, E, Up)
        self.last_fix = None    # time of the last platform fix
        self.anchor = None      # where SEARCH looks: launch point, then the last platform estimate
        self.setpoint = None
        self.t = None

    def start(self, launch_point, now):
        """Begin searching above launch_point (the child takes off from the platform)."""
        self.anchor = np.array(launch_point, dtype=float)
        self.setpoint = self.anchor + [0.0, 0.0, self.search_height]
        self.t = now

    def add_fix(self, center, stamp):
        """A platform centre (N, E, Up) from the vision node, seen at `stamp` seconds."""
        c = np.array(center, dtype=float)
        if self.platform is None or np.linalg.norm(c - self.platform) > self.jump_reset:
            # First fix, or the local frame jumped (rangefinder crossing an edge,
            # estimator reset): snap instead of averaging across the jump.
            self.platform = c
        else:
            dt = max(stamp - self.last_fix, 0.0)
            a = 1.0 - math.exp(-dt / self.filter_tau) if self.filter_tau > 0.0 else 1.0
            self.platform += a * (c - self.platform)
        self.last_fix = stamp

    def fix_age(self, now):
        return math.inf if self.last_fix is None else now - self.last_fix

    def hover_point(self):
        return None if self.platform is None else self.platform + [0.0, 0.0, self.hover_height]

    def update(self, now, position):
        """Next position setpoint (N, E, Up), given the drone's position (N, E, Up)."""
        dt = min(max(now - self.t, 0.0), 0.2)
        self.t = now
        age = self.fix_age(now)

        if self.mode == SEARCH and age <= self.fresh_age:
            self.mode = SERVO
        elif self.mode == SERVO and age > self.lost_timeout:
            # Lost the markers: climb back to search height over where the
            # platform was, where the camera's footprint is larger.
            self.mode = SEARCH
            self.anchor = self.platform.copy()

        if self.mode == SEARCH:
            goal = self.anchor + [0.0, 0.0, self.search_height]
        elif age > self.fresh_age:
            goal = self.setpoint            # brief dropout: hold still and wait
        else:
            goal = self.hover_point()
            aligned = np.linalg.norm(np.asarray(position[:2]) - goal[:2]) < self.align_tolerance
            if not aligned:
                # Centre first, then descend: descending off-centre can push
                # the platform out of the shrinking field of view.
                goal[2] = max(goal[2], self.setpoint[2])

        self.setpoint = slew(self.setpoint, goal, dt, self.max_xy_speed, self.max_z_speed)
        return self.setpoint.copy()
