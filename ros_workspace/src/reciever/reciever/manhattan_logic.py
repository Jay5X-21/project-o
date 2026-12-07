"""
Manhattan distance controller logic for the child drone (no ROS in here so it can be tested).

Moves one axis at a time toward the goal instead of flying diagonally.
Coordinates match /drone_1/position and /gcs/drone_1/control: x north, y east, z up (meters).
"""

import math

AXES = ('x', 'y', 'z')
_INDEX = {'x': 0, 'y': 1, 'z': 2}


def manhattan_distance(a, b):
    return sum(abs(a[i] - b[i]) for i in range(3))


def resolve_axis_order(order, start, goal, tolerance=0.0):
    order = str(order).strip().lower()
    if order == 'auto':
        # going up: climb first so we're clear of the ground/platform
        if goal[2] > start[2] + tolerance:
            return ['z', 'x', 'y']
        # going down or level: move horizontally first, descend last
        return ['x', 'y', 'z']
    if sorted(order) != sorted('xyz'):
        raise ValueError(
            f"axis_order must be 'auto' or a permutation of 'xyz', got {order!r}")
    return list(order)


def _clamp(value, limit):
    return max(-limit, min(limit, value))


class ManhattanController:
    """Call set_goal() once, then update() every tick with the current position."""

    def __init__(self, tolerance=0.10, lookahead=0.5, axis_order='auto'):
        if tolerance <= 0:
            raise ValueError('tolerance must be > 0')
        if lookahead <= 0:
            raise ValueError('lookahead must be > 0')
        resolve_axis_order(axis_order, (0, 0, 0), (0, 0, 0))  # fail early on a bad order

        self.tolerance = float(tolerance)
        self.lookahead = float(lookahead)
        self.axis_order = axis_order

        self.goal = None
        self.order = []
        self.hold = None        # where each non-moving axis stays
        self.axis_idx = 0       # which axis in self.order we're on

    def set_goal(self, goal, current):
        goal = tuple(float(v) for v in goal)
        current = tuple(float(v) for v in current)
        if not all(math.isfinite(v) for v in goal + current):
            raise ValueError('goal and current position must be finite numbers')

        self.goal = goal
        self.order = resolve_axis_order(
            self.axis_order, current, goal, self.tolerance)
        # axes we haven't started yet stay where the drone is now
        self.hold = list(current)
        self.axis_idx = 0

    def clear(self):
        self.goal = None
        self.order = []
        self.hold = None
        self.axis_idx = 0

    @property
    def has_goal(self):
        return self.goal is not None

    @property
    def active_axis(self):
        if self.goal is None or self.axis_idx >= len(self.order):
            return None
        return self.order[self.axis_idx]

    def arrived(self, current):
        if self.goal is None:
            return False
        return all(abs(self.goal[i] - current[i]) <= self.tolerance
                   for i in range(3))

    def distance_remaining(self, current):
        if self.goal is None:
            return 0.0
        return manhattan_distance(self.goal, current)

    def update(self, current):
        """Returns the (x, y, z_up) setpoint to send, or None if there's no goal."""
        if self.goal is None:
            return None
        current = tuple(float(v) for v in current)

        # axis close enough: lock it at the goal and move on to the next one
        while self.axis_idx < len(self.order):
            axis = self.order[self.axis_idx]
            i = _INDEX[axis]
            if abs(self.goal[i] - current[i]) <= self.tolerance:
                self.hold[i] = self.goal[i]
                self.axis_idx += 1
            else:
                break

        # all three done: just sit on the goal
        if self.axis_idx >= len(self.order):
            return self.goal

        # only move the active axis, and never more than lookahead ahead of the drone
        axis = self.order[self.axis_idx]
        i = _INDEX[axis]
        setpoint = list(self.hold)
        setpoint[i] = current[i] + _clamp(self.goal[i] - current[i],
                                          self.lookahead)
        return tuple(setpoint)
