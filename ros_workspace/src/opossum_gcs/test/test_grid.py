"""grid.py: the grid search route and the setpoint that moves along it. No ROS."""

import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from opossum_gcs.grid import Carrot, distance, grid_route, path_length  # noqa: E402


def test_grid_20_by_20():
    route = grid_route(20.0, 20.0, 2.0, 2.5)
    lanes = sorted({p[1] for p in route})
    assert lanes == pytest.approx([2.0 * i for i in range(11)])
    assert route[0] == (0.0, 0.0, 2.5)                      # starts over the start point
    assert all(0.0 <= f <= 20.0 and 0.0 <= r <= 20.0 and h == 2.5 for f, r, h in route)
    assert route[-1] == (20.0, 20.0, 2.5)                    # 11 lanes: ends at the far corner
    assert path_length(route) == pytest.approx(11 * 20.0 + 10 * 2.0)
    for a, b in zip(route[1:-1:2], route[2::2]):            # lane changes step right only
        assert a[0] == b[0] and b[1] - a[1] == pytest.approx(2.0)


def test_spacing_is_never_wider_than_asked():
    lanes = sorted({p[1] for p in grid_route(10.0, 7.0, 2.0, 1.0)})
    assert lanes[0] == 0.0 and lanes[-1] == 7.0 and len(lanes) == 5
    assert max(b - a for a, b in zip(lanes, lanes[1:])) <= 2.0


def test_bad_grid():
    with pytest.raises(ValueError):
        grid_route(20.0, 20.0, 0.0, 2.5)


def test_carrot_moves_at_speed_and_turns_corners():
    c = Carrot((0.0, 0.0, 0.0), [(1.0, 0.0, 0.0), (1.0, 1.0, 0.0)], speed=0.5, lead=1.0)
    assert c.total == pytest.approx(2.0)
    for _ in range(30):                                     # 3 s at 10 Hz, drone right on it
        c.step(c.point, 0.1)
    assert c.point == pytest.approx((1.0, 0.5, 0.0))
    assert c.travelled == pytest.approx(1.5) and c.remaining == pytest.approx(0.5)
    c.step(c.point, 10.0)
    assert c.finished and c.point == (1.0, 1.0, 0.0)


def test_carrot_waits_for_a_lagging_drone():
    c = Carrot((0.0, 0.0, 0.0), [(10.0, 0.0, 0.0)], speed=1.0, lead=1.0)
    c.step((0.0, 0.0, 0.0), 0.9)
    assert c.point == pytest.approx((0.9, 0.0, 0.0))
    c.step((-0.5, 0.0, 0.0), 1.0)                           # 1.4 m behind: hold
    assert c.waiting and c.point == pytest.approx((0.9, 0.0, 0.0))
    c.step((0.5, 0.0, 0.0), 1.0)
    assert not c.waiting and distance(c.point, (1.9, 0.0, 0.0)) < 1e-9


def test_square_spiral_covers_the_search_radius():
    import math
    import sys
    import types
    # drone_utils imports MAVROS service types; stub them so this runs without ROS.
    srv = types.ModuleType('mavros_msgs.srv')
    srv.CommandBool = srv.CommandLong = srv.SetMode = object
    sys.modules.setdefault('mavros_msgs', types.ModuleType('mavros_msgs'))
    sys.modules.setdefault('mavros_msgs.srv', srv)
    from opossum_gcs.drone_utils import square_spiral

    points = square_spiral((1.0, -2.0), 0.5, 1.5)
    assert points[0] == (1.0, -2.0)
    assert len(points) == 1 + 3 * 5
    # every point within the radius is within step / sqrt(2) of the path (the child's camera sees
    # +-0.48 m from 1 m up, so a 0.5 m step finds the platform)
    def to_path(x, y):
        best = math.inf
        for (ax, ay), (bx, by) in zip(points, points[1:]):
            dx, dy = bx - ax, by - ay
            t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
            best = min(best, math.hypot(ax + t * dx - x, ay + t * dy - y))
        return best
    worst = max(to_path(1.0 + i * 0.05, -2.0 + j * 0.05) for i in range(-30, 31) for j in range(-30, 31))
    assert worst <= 0.5 / math.sqrt(2) + 1e-9
