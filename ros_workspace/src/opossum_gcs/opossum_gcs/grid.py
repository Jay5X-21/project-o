"""Grid search route and a slowly moving setpoint along it (grid_search.py). Plain math, no ROS.

Points are in a mission frame (drone_utils.MissionFrame): x forward, y right of the start
point, z up (absolute, as the firmware takes it).
"""

import math


def distance(a, b):
    return math.sqrt(sum((p - q) ** 2 for p, q in zip(a, b)))


def grid_route(length, width, spacing, height):
    """Lawnmower over [0, length] forward x [0, width] right, starting at the start point
    (0, 0): lanes along forward, stepping right, evenly spaced and at most `spacing` apart.
    Returns [(forward, right, height), ...]."""
    if length <= 0 or width < 0 or spacing <= 0:
        raise ValueError('grid: length > 0, width >= 0 and spacing > 0 needed')
    gaps = max(1, math.ceil(width / spacing - 1e-9)) if width > 0 else 0
    lanes = [width * i / gaps for i in range(gaps + 1)] if gaps else [0.0]
    route = []
    for i, right in enumerate(lanes):
        ends = (0.0, length) if i % 2 == 0 else (length, 0.0)
        route += [(ends[0], right, height), (ends[1], right, height)]
    return route


def path_length(points):
    return sum(distance(a, b) for a, b in zip(points[:-1], points[1:]))


class Carrot:
    """A setpoint that moves along a route at `speed` (m/s), so the drone flies the route at
    that speed whatever PX4's own speed limit. It waits while the drone is more than `lead`
    metres from it (wind, a slow climb), so it never runs away."""

    def __init__(self, start, route, speed, lead):
        self.point = tuple(float(v) for v in start)
        self.route = [tuple(float(v) for v in p) for p in route]
        self.speed = float(speed)
        self.lead = float(lead)
        self.total = path_length([self.point] + self.route)
        self.travelled = 0.0
        self.waiting = False

    @property
    def finished(self):
        """The setpoint has reached the end of the route."""
        return not self.route

    @property
    def remaining(self):
        return max(self.total - self.travelled, 0.0)

    def step(self, position, dt):
        """Move the setpoint on by speed * dt (unless the drone at `position` lags). Returns it."""
        self.waiting = distance(position, self.point) > self.lead
        if self.waiting:
            return self.point
        budget = self.speed * max(dt, 0.0)
        while budget > 1e-9 and self.route:
            target = self.route[0]
            d = distance(self.point, target)
            if d <= budget:
                self.point = target
                self.route.pop(0)
                self.travelled += d
                budget -= d
            else:
                k = budget / d
                self.point = tuple(p + (t - p) * k for p, t in zip(self.point, target))
                self.travelled += budget
                budget = 0.0
        return self.point
