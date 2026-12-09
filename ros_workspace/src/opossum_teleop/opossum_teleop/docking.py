"""Tag-guided landing on the parent's platform, for child_teleop. No ROS here.

The landing of reciever/cube_mission.py, which was flown; the defaults below are its
constants and the notes on them come from its test flights.

Positions are the child's PX4 local frame (North, East, Up). Local Up comes from the
downward rangefinder, so over the platform, Up minus docked_up (Up read while resting on
the platform or ground, before takeoff) is the height above the docked position.

The setpoint is steered over the platform centre from child_vision's fixes. It only comes
down while the drone is centred on the platform, to a tolerance that shrinks with height
as the camera's view does; well off centre it climbs to keep the platform in view. Below
blind_height the tags leave the camera frame, so the last fix is used. At cut_height
above the docked height, centred, the motors are cut (a plain disarm is refused while
PX4 thinks it is flying).
"""

import math
from dataclasses import dataclass


@dataclass
class DockParams:
    search_height: float = 0.4        # m above docked: wait here for a fix (the 1.2 in tags are too small from higher)
    descent_rate: float = 0.25        # m/s above slow_height
    slow_height: float = 0.3          # m, below this descend at final_descent_rate (the drifts in test
                                      #   logs 76/77 started around 0.3-0.4 m at 0.25 m/s)
    final_descent_rate: float = 0.1   # m/s
    lead_time: float = 1.0            # s, the setpoint may lead the drone down by rate x this: PX4
                                      #   trails a moving position setpoint by about rate / MPC_Z_P
    climb_rate: float = 0.05          # m/s, climb while well off centre, to widen the camera's view
    max_xy_speed: float = 0.09        # m/s, setpoint slew toward the platform centre
    align_tolerance: float = 0.09     # m, only descend this close to the centre ...
    align_ratio: float = 0.4          # ... or align_ratio x height when lower (the camera sees about
    align_min: float = 0.05           #   +-0.64 x height), but at least align_min. Twice off: climb
    fresh_age: float = 0.5            # s, an older fix doesn't count as seeing the platform (the test
                                      #   bags had 5-13 gaps over 0.2 s per landing at 20-25 fixes/s)
    lost_time: float = 1.0            # s without a fix before going back to search_height; shorter: hold
    blind_height: float = 0.05        # m, below this finish on the last fix: under 5 cm the camera misses
                                      #   the tags in 25-55% of 0.1 s windows, under 2 cm in nearly all
    cut_height: float = 0.05          # m above docked to cut the motors: ground effect holds the drone
                                      #   2-5 cm up for seconds, and it drifts off meanwhile
    sink: float = 0.1                 # m the setpoint may go below the docked height (ground effect)
    timeout: float = 55.0             # s, then PX4 land in place


class Docking:
    """One landing attempt. Call step() every control period and fly `setpoint`."""

    def __init__(self, setpoint, docked_up, params):
        self.setpoint = list(setpoint)    # (North, East, Up)
        self.docked_up = docked_up
        self.p = params
        self.elapsed = 0.0

    def step(self, dt, position, platform, platform_age):
        """Advance by dt seconds.

        position: (North, East, Up) of the drone. platform: (North, East) of the last
        platform fix, or None. platform_age: seconds since that fix.
        Returns (action, status): action is None (keep flying setpoint), 'cut' (motors
        off now: docked) or 'timeout'; status is a line for the log.
        """
        p, sp = self.p, self.setpoint
        self.elapsed += dt

        if self.elapsed > p.timeout:
            return 'timeout', f'not down on the platform after {p.timeout:.0f} s'

        x, y, z = position
        height = z - self.docked_up
        fresh = platform is not None and platform_age < p.fresh_age

        if platform is not None:
            # Steer over the platform centre (the last one seen, if out of view).
            px, py = platform
            dx, dy = px - sp[0], py - sp[1]
            k = min(1.0, p.max_xy_speed * dt / max(math.hypot(dx, dy), 1e-9))
            sp[0] += k * dx
            sp[1] += k * dy
            error = math.hypot(x - px, y - py)

        if fresh or (platform is not None and height < p.blind_height):
            tol = max(p.align_min, min(p.align_tolerance, p.align_ratio * height))
            seen = 'tags' if fresh else 'blind'
            status = f'{seen}: {height:.3f} m above docked, {error:.3f} m off centre (tolerance {tol:.3f})'

            if height < p.cut_height and error < tol:
                return 'cut', status

            if error < tol:
                # Descend. The lead limit makes the switch to the slow rate take effect:
                # otherwise the setpoint stays 25 cm ahead and the drone keeps coming down fast.
                rate = p.descent_rate if height > p.slow_height else p.final_descent_rate
                sp[2] = max(sp[2] - rate * dt, z - rate * p.lead_time, self.docked_up - p.sink)
            elif error > 2 * tol:
                # Drifting off: climb to keep the platform in view while the drone
                # re-centres, instead of losing it low down.
                climb = min(max(sp[2], z) + p.climb_rate * dt, self.docked_up + p.search_height)
                sp[2] = max(sp[2], climb)
            return None, status

        if platform is not None and platform_age < p.lost_time:
            # A short gap in the fixes: stop descending and wait.
            sp[2] = max(sp[2], z)
            return None, f'gap in the platform fixes, {height:.2f} m above docked: holding'

        # No platform in view: go to search_height (down, or back up if the fix was lost
        # lower) and wait for one.
        step = p.descent_rate * dt
        sp[2] += max(-step, min(step, self.docked_up + p.search_height - sp[2]))
        return None, f'no platform fix, {height:.2f} m above docked: looking'
