"""The grid route for grid_flight, with no ROS: tested in test/test_grid_plan.py.

A square of `size` metres starting at the takeoff spot and extending forward and to the right
(or left) of where the drone faces at takeoff. Lanes run forward and back, evenly spaced and at
most `spacing` apart, stepping sideways. The route climbs straight up over the takeoff spot to
`height`, flies the lanes, and comes back over the takeoff spot at `height` to land.
"""

import math

FEET = 0.3048


def grid_waypoints(size, height, spacing, side='right'):
    """[(forward, right, up), ...] metres from the takeoff spot on the ground, in flying order:
    first and last straight above the takeoff spot."""
    if size <= 0 or spacing <= 0 or height <= 0:
        raise ValueError('grid: size, spacing and height must be positive')
    if side not in ('right', 'left'):
        raise ValueError("side must be 'right' or 'left'")
    s = 1.0 if side == 'right' else -1.0

    gaps = max(1, math.ceil(size / spacing - 1e-9))
    lanes = [size * i / gaps for i in range(gaps + 1)]

    route = [(0.0, 0.0, height)]
    for i, right in enumerate(lanes):
        ends = (0.0, size) if i % 2 == 0 else (size, 0.0)
        for forward in ends:
            point = (forward, s * right, height)
            if point != route[-1]:
                route.append(point)
    if route[-1] != route[0]:
        route.append(route[0])
    return route


def route_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))
