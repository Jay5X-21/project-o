"""Tests for the collision watcher logic. No ROS needed: python3 -m pytest test_collision.py"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ros_workspace.src.docking.collision import FrameOffset, Limits, check  # noqa: E402

L = Limits()   # keep-out 0.62 m, needs 0.27 m over the parent's top, corridor 0.12 m


def test_far_away_is_clear():
    assert not check((2.0, 0.0), 0.0).danger


def test_beside_the_parent_and_low_trips():
    r = check((0.45, 0.0), 0.05)
    assert r.danger and 'too close' in r.reason


def test_flying_well_above_the_parent_is_fine():
    assert not check((0.3, 0.2), 1.0).danger


def test_docking_straight_down_the_corridor_is_allowed():
    for h in (1.0, 0.5, 0.2, 0.05, 0.0):
        assert not check((0.03, -0.02), h, climb_rate=-0.2).danger


def test_descending_off_center_onto_the_arms_trips():
    assert check((0.25, 0.0), 0.1).danger


def test_heading_into_the_parent_trips_before_contact():
    # 0.9 m away (outside the 0.62 m ring) but closing at 1 m/s, low
    r = check((0.9, 0.0), 0.05, rel_vel_h=(-1.0, 0.0))
    assert r.danger and 'closing in' in r.reason


def test_moving_away_does_not_trip():
    assert not check((0.7, 0.0), 0.05, rel_vel_h=(1.0, 0.0)).danger


def test_climbing_over_the_parent_does_not_trip():
    # sideways approach but already climbing fast enough to clear it
    assert not check((0.9, 0.0), 0.4, rel_vel_h=(-0.5, 0.0), climb_rate=0.5).danger


def test_frame_offset_from_docking_and_vision():
    off = FrameOffset()
    assert off.parent_in_child_frame((0, 0, 0)) is None
    # child frame is shifted 5 m north, 3 m west of the parent's
    off.from_docked((5.0, -3.0, 0.0), (0.0, 0.0, 0.0))
    assert off.parent_in_child_frame((1.0, 1.0, 0.0)) == (6.0, -2.0)
    # vision keeps it honest if the frames drift
    for _ in range(50):
        off.from_vision((5.5, -3.0, 1.0), (0.5, 0.1), (0.0, 0.0, 0.0))
    assert abs(off.offset[0] - 6.0) < 1e-3 and abs(off.offset[1] + 2.9) < 1e-3
