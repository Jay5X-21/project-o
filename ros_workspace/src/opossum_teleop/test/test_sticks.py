"""Stick maths tests. No ROS needed: python3 -m pytest test (from the package folder)."""

import math

import pytest

from opossum_teleop.sticks import Limits, deadzone, distance, move_setpoint, yaw_to_quaternion

CENTRED = (0.0, 0.0, 0.0, 0.0)


def limits(**overrides):
    values = dict(home=(0.0, 0.0), speed=1.0, climb_rate=0.5, yaw_rate=math.radians(45.0), max_lead=1.0,
                  max_distance=5.0, min_height=0.5, max_height=3.0)
    values.update(overrides)
    return Limits(**values)


def test_deadzone():
    assert deadzone(0.05, 0.1) == 0.0
    assert deadzone(-0.1, 0.1) == 0.0
    assert deadzone(1.0, 0.1) == pytest.approx(1.0)
    assert deadzone(-0.55, 0.1) == pytest.approx(-0.5)
    assert deadzone(1.3, 0.1) == pytest.approx(1.0)


def test_centred_sticks_hold_the_setpoint():
    # Even with the drone blown off it: the setpoint does not chase the drone.
    setpoint, heading = move_setpoint((1.0, 2.0, 1.5), 0.3, (3.0, 2.0, 1.0), CENTRED, 0.1, limits())
    assert setpoint == (1.0, 2.0, 1.5)
    assert heading == 0.3


def test_right_stick_follows_the_nose():
    east = math.pi / 2
    forward, _ = move_setpoint((0.0, 0.0, 1.5), east, (0.0, 0.0, 1.5), (1.0, 0.0, 0.0, 0.0), 0.1, limits())
    right, _ = move_setpoint((0.0, 0.0, 1.5), east, (0.0, 0.0, 1.5), (0.0, 1.0, 0.0, 0.0), 0.1, limits())
    assert forward == pytest.approx((0.0, 0.1, 1.5))    # facing East, forward is East
    assert right == pytest.approx((-0.1, 0.0, 1.5))     # and right is South


def test_left_stick_climbs_and_turns_clockwise():
    setpoint, heading = move_setpoint((0.0, 0.0, 1.5), 0.0, (0.0, 0.0, 1.5), (0.0, 0.0, 1.0, 1.0), 0.1, limits())
    assert setpoint == pytest.approx((0.0, 0.0, 1.55))
    assert heading == pytest.approx(math.radians(4.5))

    _, heading = move_setpoint((0.0, 0.0, 1.5), math.pi - 0.01, (0.0, 0.0, 1.5), (0.0, 0.0, 0.0, 1.0), 1.0, limits())
    assert -math.pi < heading < 0.0                     # wrapped past South


def test_setpoint_stays_on_a_leash():
    # The drone does not move: full forward stick only gets the setpoint max_lead ahead.
    setpoint = (0.0, 0.0, 1.5)
    for _ in range(100):
        setpoint, _ = move_setpoint(setpoint, 0.0, (0.0, 0.0, 1.5), (1.0, 0.0, 0.0, 0.0), 0.1, limits())
    assert setpoint == pytest.approx((1.0, 0.0, 1.5))


def test_fence_and_height_limits():
    # The drone follows the setpoint exactly: full forward and up for 20 s.
    setpoint = (0.0, 0.0, 1.5)
    for _ in range(200):
        setpoint, _ = move_setpoint(setpoint, 0.0, setpoint, (1.0, 0.0, 1.0, 0.0), 0.1, limits())
    assert setpoint == pytest.approx((5.0, 0.0, 3.0))

    for _ in range(200):
        setpoint, _ = move_setpoint(setpoint, 0.0, setpoint, (0.0, 0.0, -1.0, 0.0), 0.1, limits())
    assert setpoint[2] == pytest.approx(0.5)


def test_leash_never_grows_past_a_lagging_drone():
    # Drone 1.5 m behind the setpoint (wind): stick input must not push the setpoint further away.
    setpoint, _ = move_setpoint((1.5, 0.0, 1.5), 0.0, (0.0, 0.0, 1.5), (1.0, 0.0, 0.0, 0.0), 0.1, limits())
    assert distance(setpoint, (0.0, 0.0, 1.5)) <= 1.5 + 1e-9


def test_firmware_reads_the_yaw_back():
    # child_link's on_control (the C6 firmware's control_callback)
    for yaw in (0.0, 1.0, -2.5, math.pi / 2):
        x, y, z, w = yaw_to_quaternion(yaw)
        assert math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) == pytest.approx(yaw)
