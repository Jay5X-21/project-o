"""Platform landing tests. No ROS needed: python3 -m pytest test (from the package folder)."""

import math

import pytest

from opossum_teleop.docking import DockParams, Docking

DT = 0.1
DOCKED_UP = 0.08           # rangefinder reading at rest
PLATFORM = (2.0, -1.0)     # platform centre (N, E)


def fly(drone, setpoint, dt=DT):
    """PX4-ish position control: P gain 1, 1 m/s horizontal and vertical limits."""
    return [d + max(-1.0, min(1.0, s - d)) * dt for d, s in zip(drone, setpoint)]


def sees_platform(drone):
    """The camera sees the tags while they are in view: about +-0.64 x height off centre."""
    height = drone[2] - DOCKED_UP
    off = math.hypot(drone[0] - PLATFORM[0], drone[1] - PLATFORM[1])
    return 0.05 <= height <= 1.5 and off < 0.64 * height


def land(start, params=DockParams(), vision=sees_platform, seconds=60.0):
    drone = list(start)
    docking = Docking(drone, DOCKED_UP, params)
    platform, age = None, math.inf
    for _ in range(int(seconds / DT)):
        if vision(drone):
            platform, age = PLATFORM, 0.0
        else:
            age += DT
        action, _ = docking.step(DT, drone, platform, age)
        if action:
            return action, drone, docking
        drone = fly(drone, docking.setpoint)
    return None, drone, docking


def test_centred_landing_cuts_just_above_the_docked_height():
    action, drone, docking = land((PLATFORM[0], PLATFORM[1], DOCKED_UP + 1.0))
    assert action == 'cut'
    assert drone[2] - DOCKED_UP < DockParams.cut_height
    assert math.hypot(drone[0] - PLATFORM[0], drone[1] - PLATFORM[1]) < DockParams.align_min
    assert docking.elapsed < 20.0


def test_off_centre_slides_over_then_lands():
    action, drone, docking = land((PLATFORM[0] + 0.3, PLATFORM[1] + 0.2, DOCKED_UP + 0.8))
    assert action == 'cut'
    assert math.hypot(drone[0] - PLATFORM[0], drone[1] - PLATFORM[1]) < DockParams.align_min


def test_setpoint_slides_no_faster_than_max_xy_speed():
    docking = Docking((0.0, 0.0, 1.0), DOCKED_UP, DockParams())
    docking.step(1.0, (0.0, 0.0, 1.0), (3.0, 4.0), 0.0)
    assert math.hypot(docking.setpoint[0], docking.setpoint[1]) == pytest.approx(DockParams.max_xy_speed)


def test_no_descent_while_off_centre():
    # Fresh fix 0.3 m away at 0.6 m: well outside the tolerance, so it never comes down.
    start = (PLATFORM[0] + 0.3, PLATFORM[1], DOCKED_UP + 0.6)
    docking = Docking(start, DOCKED_UP, DockParams())
    for _ in range(10):
        docking.step(DT, start, PLATFORM, 0.0)
    assert docking.setpoint[2] >= start[2]


def test_without_a_fix_it_waits_at_search_height():
    action, drone, docking = land((5.0, 5.0, DOCKED_UP + 1.2), vision=lambda d: False, seconds=10.0)
    assert action is None
    assert docking.setpoint[:2] == [5.0, 5.0]                       # stays where it is
    assert docking.setpoint[2] == pytest.approx(DOCKED_UP + DockParams.search_height)


def test_short_gap_holds_height():
    drone = (PLATFORM[0], PLATFORM[1], DOCKED_UP + 0.5)
    docking = Docking(drone, DOCKED_UP, DockParams())
    docking.step(DT, drone, PLATFORM, DockParams.fresh_age + 0.1)    # stale, not yet lost
    assert docking.setpoint[2] >= drone[2]


def test_blind_at_the_bottom_finishes_on_the_last_fix():
    drone = (PLATFORM[0], PLATFORM[1], DOCKED_UP + 0.03)             # below blind_height
    action, _ = Docking(drone, DOCKED_UP, DockParams()).step(DT, drone, PLATFORM, 5.0)
    assert action == 'cut'


def test_timeout():
    params = DockParams(timeout=2.0)
    action, _, _ = land((5.0, 5.0, 1.0), params=params, vision=lambda d: False, seconds=5.0)
    assert action == 'timeout'

