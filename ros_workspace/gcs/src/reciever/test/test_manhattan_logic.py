"""Tests for the Manhattan controller logic.  Run:  pytest test/ (no ROS needed)."""

import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'reciever'))
from manhattan_logic import (  # noqa: E402
    ManhattanController, manhattan_distance, resolve_axis_order)


def simulate(ctrl, start, goal, steps=2000, dt=0.05, speed=0.8, noise=0.0, seed=0):
    """Fake drone: flies toward each setpoint at `speed` m/s (like PX4 would)."""
    rng = random.Random(seed)
    pos = list(start)
    ctrl.set_goal(goal, pos)
    path = [(tuple(pos), None)]
    for _ in range(steps):
        meas = tuple(p + rng.gauss(0, noise) for p in pos)
        sp = ctrl.update(meas)
        delta = [sp[i] - pos[i] for i in range(3)]
        norm = sum(d * d for d in delta) ** 0.5
        if norm > 1e-9:
            k = min(1.0, speed * dt / norm)
            pos = [pos[i] + k * delta[i] for i in range(3)]
        path.append((tuple(pos), ctrl.active_axis))
        if ctrl.active_axis is None and ctrl.arrived(pos):
            break
    return pos, path


def test_manhattan_distance():
    assert manhattan_distance((0, 0, 0), (1, -2, 3)) == 6


def test_auto_order_climbs_first_and_descends_last():
    assert resolve_axis_order('auto', (0, 0, 1), (2, 2, 2)) == ['z', 'x', 'y']
    assert resolve_axis_order('auto', (0, 0, 2), (2, 2, 1)) == ['x', 'y', 'z']
    assert resolve_axis_order('zyx', (0, 0, 0), (1, 1, 1)) == ['z', 'y', 'x']
    with pytest.raises(ValueError):
        resolve_axis_order('xx', (0, 0, 0), (1, 1, 1))


def test_reaches_goal():
    ctrl = ManhattanController(tolerance=0.05, lookahead=0.5)
    pos, _ = simulate(ctrl, (0, 0, 1.5), (2.0, -1.0, 0.8))
    assert ctrl.arrived(pos)
    assert ctrl.update(pos) == (2.0, -1.0, 0.8)


def test_moves_one_axis_at_a_time():
    ctrl = ManhattanController(tolerance=0.05, lookahead=0.5, axis_order='xyz')
    start, goal = (0.0, 0.0, 1.0), (1.5, 1.0, 2.0)
    _, path = simulate(ctrl, start, goal)
    for pos, axis in path:
        if axis == 'x':      # y, z must still be at the start
            assert abs(pos[1] - start[1]) < 1e-6 and abs(pos[2] - start[2]) < 1e-6
        elif axis == 'y':    # x settled near goal, z still at start
            assert abs(pos[0] - goal[0]) <= 0.05 + 1e-6
            assert abs(pos[2] - start[2]) < 1e-6
    # Travelled roughly the Manhattan distance, not more.
    travelled = sum(manhattan_distance(path[i][0], path[i + 1][0])
                    for i in range(len(path) - 1))
    assert travelled == pytest.approx(manhattan_distance(start, goal), abs=0.2)


def test_setpoint_never_jumps_more_than_lookahead():
    ctrl = ManhattanController(tolerance=0.05, lookahead=0.3)
    ctrl.set_goal((10, 0, 1), (0, 0, 1))
    sp = ctrl.update((0, 0, 1))
    assert sp == pytest.approx((0.3, 0, 1))


def test_skips_axes_already_at_goal():
    ctrl = ManhattanController(tolerance=0.1, axis_order='xyz')
    ctrl.set_goal((0.05, 2.0, 1.0), (0.0, 0.0, 1.0))
    ctrl.update((0.0, 0.0, 1.0))
    assert ctrl.active_axis == 'y'


def test_handles_noisy_position():
    ctrl = ManhattanController(tolerance=0.08, lookahead=0.5)
    pos, _ = simulate(ctrl, (0, 0, 1.0), (1.0, 1.0, 1.5), noise=0.01, seed=3)
    assert all(abs(p - g) < 0.15 for p, g in zip(pos, (1.0, 1.0, 1.5)))


def test_no_goal_returns_none_and_bad_input_rejected():
    ctrl = ManhattanController()
    assert ctrl.update((0, 0, 0)) is None
    with pytest.raises(ValueError):
        ctrl.set_goal((float('nan'), 0, 0), (0, 0, 0))
    with pytest.raises(ValueError):
        ManhattanController(tolerance=0)
