"""The cube routes for cube_flight, with no ROS: tested in test/test_cube.py.

The cube stands on the takeoff spot: one bottom corner straight above it, at `bottom` m,
and it extends forward and to the right (or left) of where the drone faces at takeoff.

Two routes, both from that corner back to it:
  edges  every one of the 12 edges (default). Every corner joins 3 edges, so no route can
         fly each edge once: the shortest takes 16 legs, the bottom square, up, the top
         square, then down and up through the other three verticals (4 edges flown twice).
  loop   the old cube_mission.py's route (git history, before 2026-12-04, written for the
         child): one loop through the 8 corners, A B C D up E F G H down to A. 8 legs,
         8 of the 12 edges.
"""

import math

# Corners as (forward, right, up) in units of the side, in flying order.
CUBE_ROUTE = [
    (0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 0),     # bottom square
    (0, 0, 1),                                                 # up the first vertical
    (1, 0, 1), (1, 1, 1), (0, 1, 1), (0, 0, 1),                # top square
    (1, 0, 1), (1, 0, 0),                                      # down the second vertical
    (1, 1, 0), (1, 1, 1),                                      # up the third
    (0, 1, 1), (0, 1, 0),                                      # down the fourth
    (0, 0, 0),                                                 # back to the start corner
]


# The old cube_mission.py's corners A B C D E F G H A (its x North = forward, y East = right).
LOOP_ROUTE = [
    (0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0),                # A B C D: bottom, three sides
    (0, 1, 1),                                                 # E: up from D
    (1, 1, 1), (1, 0, 1), (0, 0, 1),                           # F G H: top, three sides
    (0, 0, 0),                                                 # A: down from H
]

ROUTES = {'edges': CUBE_ROUTE, 'loop': LOOP_ROUTE}


def cube_corners(size, bottom, side='right', route='edges'):
    """The route's corners as (forward, right, up) metres from the takeoff spot on the ground."""
    if side not in ('right', 'left'):
        raise ValueError("side must be 'right' or 'left'")
    if route not in ROUTES:
        raise ValueError(f"route must be one of {sorted(ROUTES)}")
    s = 1.0 if side == 'right' else -1.0
    return [(f * size, s * r * size, bottom + u * size) for f, r, u in ROUTES[route]]


def to_local(offset, home, heading):
    """(forward, right, up) from home -> local (North, East, Up).

    home: (North, East, Up) of the takeoff spot; heading: clockwise from North (PX4 yaw).
    """
    forward, right, up = offset
    c, s = math.cos(heading), math.sin(heading)
    return (home[0] + forward * c - right * s,
            home[1] + forward * s + right * c,
            home[2] + up)


def carrot(start, end, travelled):
    """The point `travelled` m along the straight line start -> end, stopping at end."""
    length = math.dist(start, end)
    if length < 1e-9 or travelled >= length:
        return tuple(end)
    k = max(travelled, 0.0) / length
    return tuple(a + k * (b - a) for a, b in zip(start, end))
