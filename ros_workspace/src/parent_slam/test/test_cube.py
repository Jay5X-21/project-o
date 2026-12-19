"""The cube routes. python3 -m pytest test (from the package folder)."""

import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

from parent_slam.cube import carrot, cube_corners, to_local  # noqa: E402


def edges_of(corners):
    return {frozenset((a, b)) for a, b in zip(corners, corners[1:])}


def all_cube_edges(size, bottom, s=1.0):
    pts = [(f * size, s * r * size, bottom + u * size) for f in (0, 1) for r in (0, 1) for u in (0, 1)]
    return {frozenset((a, b)) for a in pts for b in pts
            if a < b and math.isclose(math.dist(a, b), size)}


def test_edges_route_flies_every_edge_and_comes_back():
    corners = cube_corners(1.0, 1.5)
    assert len(corners) == 17                             # 16 legs
    assert corners[0] == corners[-1] == (0.0, 0.0, 1.5)   # over the takeoff spot
    assert edges_of(corners) == all_cube_edges(1.0, 1.5)
    for a, b in zip(corners, corners[1:]):                # every leg is one edge
        assert math.dist(a, b) == pytest.approx(1.0)


def test_loop_route_is_the_old_scripts():
    corners = cube_corners(1.0, 1.5, route='loop')
    # A B C D E F G H A of the old cube_mission.py (x North = forward, y East = right)
    x0, y0, x1, y1, z0, z1 = 0.0, 0.0, 1.0, 1.0, 1.5, 2.5
    assert corners == [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                       (x0, y1, z1), (x1, y1, z1), (x1, y0, z1), (x0, y0, z1), (x0, y0, z0)]
    assert len(edges_of(corners) & all_cube_edges(1.0, 1.5)) == 8


def test_left_and_size():
    corners = cube_corners(0.5, 1.0, side='left')
    assert edges_of(corners) == all_cube_edges(0.5, 1.0, s=-1.0)
    assert min(r for _, r, _ in corners) == -0.5


def test_cube_follows_the_takeoff_heading():
    home = (10.0, -3.0, 0.2)
    east = math.pi / 2
    assert to_local((1.0, 0.0, 1.5), home, east) == pytest.approx((10.0, -2.0, 1.7))   # forward = East
    assert to_local((0.0, 1.0, 1.5), home, east) == pytest.approx((9.0, -3.0, 1.7))    # right = South


def test_carrot_moves_along_the_edge_and_stops_at_the_corner():
    assert carrot((0, 0, 1), (1, 0, 1), 0.25) == pytest.approx((0.25, 0, 1))
    assert carrot((0, 0, 1), (1, 0, 1), 5.0) == (1, 0, 1)
    assert carrot((0, 0, 1), (0, 0, 1), 0.5) == (0, 0, 1)
