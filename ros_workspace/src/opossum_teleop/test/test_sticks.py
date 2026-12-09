"""Stick maths tests. No ROS needed: python3 -m pytest test (from the package folder)."""

import math

import pytest

from opossum_teleop.sticks import (Limits, Speedometer, clamp_setpoint, deadzone, fence_velocity,
                                   stick_velocity, wrap_angle, yaw_to_quaternion)


def limits(**overrides):
    values = dict(home=(0.0, 0.0), speed=1.0, climb_rate=0.5, yaw_rate=math.radians(45.0),
                  max_distance=5.0, min_height=0.5, max_height=3.0)
    values.update(overrides)
    return Limits(**values)


def test_deadzone():
    assert deadzone(0.05, 0.1) == 0.0
    assert deadzone(-0.1, 0.1) == 0.0
    assert deadzone(1.0, 0.1) == pytest.approx(1.0)
    assert deadzone(-0.55, 0.1) == pytest.approx(-0.5)
    assert deadzone(1.3, 0.1) == pytest.approx(1.0)


def test_centred_sticks_ask_for_nothing():
    assert stick_velocity((0.0, 0.0, 0.0, 0.0), 1.0, limits()) == pytest.approx((0.0, 0.0, 0.0, 0.0))


def test_right_stick_follows_the_nose():
    east = math.pi / 2
    forward = stick_velocity((1.0, 0.0, 0.0, 0.0), east, limits())
    right = stick_velocity((0.0, 1.0, 0.0, 0.0), east, limits())
    assert forward == pytest.approx((0.0, 1.0, 0.0, 0.0))    # facing East, forward is East
    assert right == pytest.approx((-1.0, 0.0, 0.0, 0.0))     # and right is South


def test_left_stick_climbs_and_turns_clockwise():
    v = stick_velocity((0.0, 0.0, 1.0, 1.0), 0.0, limits())
    assert v == pytest.approx((0.0, 0.0, 0.5, math.radians(45.0)))
    assert wrap_angle(math.pi - 0.01 + 0.1) < 0.0              # turning past South wraps


def test_fence_slows_the_drone_down_to_a_stop():
    # Flying North at full speed, 4.5 m out of 5: only 0.5 m/s left, then nothing at the fence.
    full_north = (1.0, 0.0, 0.0, 0.0)
    assert fence_velocity(full_north, (2.0, 0.0, 1.5), limits())[0] == pytest.approx(1.0)
    assert fence_velocity(full_north, (4.5, 0.0, 1.5), limits())[0] == pytest.approx(0.5)
    assert fence_velocity(full_north, (5.0, 0.0, 1.5), limits())[0] == pytest.approx(0.0)
    assert fence_velocity(full_north, (6.0, 0.0, 1.5), limits())[0] == pytest.approx(0.0)


def test_fence_lets_the_drone_back_in_and_along():
    assert fence_velocity((-1.0, 0.0, 0.0, 0.0), (5.0, 0.0, 1.5), limits())[:2] == pytest.approx((-1.0, 0.0))
    # Sliding along the fence keeps the sideways part.
    assert fence_velocity((1.0, 1.0, 0.0, 0.3), (5.0, 0.0, 1.5), limits()) == pytest.approx((0.0, 1.0, 0.0, 0.3))
    # Measured from home, not from the origin.
    assert fence_velocity((1.0, 0.0, 0.0, 0.0), (5.0, 0.0, 1.5), limits(home=(3.0, 0.0)))[0] == pytest.approx(1.0)


def test_height_limits():
    up, down = (0.0, 0.0, 0.5, 0.0), (0.0, 0.0, -0.5, 0.0)
    assert fence_velocity(up, (0.0, 0.0, 2.8), limits())[2] == pytest.approx(0.2)
    assert fence_velocity(up, (0.0, 0.0, 3.2), limits())[2] == pytest.approx(0.0)
    assert fence_velocity(down, (0.0, 0.0, 0.7), limits())[2] == pytest.approx(-0.2)
    assert fence_velocity(down, (0.0, 0.0, 0.4), limits())[2] == pytest.approx(0.0)
    assert fence_velocity(up, (0.0, 0.0, 0.4), limits())[2] == pytest.approx(0.5)     # back up is fine


def test_flying_into_the_fence_stops_at_it():
    # The drone follows the velocity exactly: full forward and up for 20 s.
    position, dt = (0.0, 0.0, 1.5), 0.05
    for _ in range(400):
        v = fence_velocity(stick_velocity((1.0, 0.0, 1.0, 0.0), 0.0, limits()), position, limits())
        position = tuple(p + q * dt for p, q in zip(position, v[:3]))
    assert position[0] == pytest.approx(5.0, abs=0.01)
    assert position[0] <= 5.0
    assert position[2] == pytest.approx(3.0, abs=0.01)
    assert position[2] <= 3.0


def test_hold_is_clamped_into_the_fence():
    assert clamp_setpoint((6.0, 0.0, 3.5), limits()) == pytest.approx((5.0, 0.0, 3.0))
    assert clamp_setpoint((1.0, 2.0, 0.2), limits()) == pytest.approx((1.0, 2.0, 0.5))


def test_speedometer():
    meter = Speedometer(window=0.3)
    assert meter.speed(0.0) is None
    meter.add(0.0, (0.0, 0.0, 1.5))
    assert meter.speed(0.0) is None                             # one position: unknown

    for i in range(1, 11):                                      # 1 m/s North, 20 Hz
        meter.add(i * 0.05, (i * 0.05, 0.0, 1.5))
    assert meter.speed(0.5) == pytest.approx(1.0)

    for i in range(11, 21):                                     # stopped
        meter.add(i * 0.05, (0.5, 0.0, 1.5))
    assert meter.speed(1.0) == pytest.approx(0.0)
    assert meter.speed(2.0) is None                             # no position for 1 s: unknown


def test_child_link_reads_the_yaw_back():
    # child_link's on_control
    for yaw in (0.0, 1.0, -2.5, math.pi / 2):
        x, y, z, w = yaw_to_quaternion(yaw)
        assert math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) == pytest.approx(yaw)
