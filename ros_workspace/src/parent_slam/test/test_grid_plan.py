"""The grid route for grid_flight. python3 -m pytest test (from the package folder)."""

import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

from parent_slam.grid_plan import FEET, grid_waypoints, route_length  # noqa: E402


def test_30_ft_grid_at_3_m():
    size = 30 * FEET
    route = grid_waypoints(size, 3.0, 2.0)
    assert route[0] == route[-1] == (0.0, 0.0, 3.0)          # up over the takeoff spot, back there
    assert all(z == 3.0 for _, _, z in route)
    lanes = sorted({r for _, r, _ in route})
    assert len(lanes) == 6                                     # 9.14 m at most 2 m apart: 5 gaps
    assert lanes[0] == 0.0 and lanes[-1] == pytest.approx(size)
    gaps = [b - a for a, b in zip(lanes, lanes[1:])]
    assert max(gaps) <= 2.0 and min(gaps) == pytest.approx(max(gaps))
    for _, r, _ in route:                                      # inside the square
        assert -1e-9 <= r <= size + 1e-9
    for a, b in zip(route[1:-2], route[2:-1]):                 # lanes and steps are axis-aligned
        assert a[0] == b[0] or a[1] == b[1]
    assert route_length(route) == pytest.approx(6 * size + size + size)   # lanes, steps, return


def test_left_mirrors_right():
    right = grid_waypoints(5.0, 2.0, 1.0, 'right')
    left = grid_waypoints(5.0, 2.0, 1.0, 'left')
    assert [(f, -r, z) for f, r, z in right] == left


def test_odd_lane_count_returns_from_the_far_end():
    route = grid_waypoints(4.0, 3.0, 2.0)                      # 3 lanes: ends at the far end
    assert route[-2] == (4.0, 4.0, 3.0)
    assert route[-1] == (0.0, 0.0, 3.0)


def test_bad_input():
    with pytest.raises(ValueError):
        grid_waypoints(0.0, 3.0, 2.0)
    with pytest.raises(ValueError):
        grid_waypoints(5.0, 3.0, 2.0, 'up')
