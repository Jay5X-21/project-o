"""
Our goal: Convert coordinates between PX4 and ROS 2, and perform basic position and angle calculations.

Project Opossum - Coordinate Frame Utilities

Coordinate conventions:
    NED: North, East, Down (PX4)
    ENU: East, North, Up (ROS)
    Legacy (older) position: North, East, Up
    Legacy (older)velocity: North, East, Down

Units:
    Position: meters
    Velocity: meters/second
    Angles: radians
"""

import math


# Convert PX4 NED coordinates to ROS ENU
def ned_to_enu(x, y, z):
    return (y, x, -z)


# Convert ROS ENU coordinates to PX4 NED
def enu_to_ned(x, y, z):
    return (y, x, -z)


# Convert existing firmware position to ENU
def legacy_position_to_enu(x, y, z_up):
    return (y, x, z_up)


# Convert existing firmware velocity to ENU
def legacy_velocity_to_enu(vx, vy, vz_down):
    return (vy, vx, -vz_down)


# Keep angles between -pi and pi
def normalize_angle(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


# Convert yaw between NED and ENU
def yaw_ned_to_enu(yaw_ned):
    return normalize_angle(math.pi / 2 - yaw_ned)


def yaw_enu_to_ned(yaw_enu):
    return normalize_angle(math.pi / 2 - yaw_enu)


# Calculate displacement from current to target
def position_error(target, current):
    return tuple(target[i] - current[i] for i in range(3))


# Calculate distance between two positions
def distance_3d(position_a, position_b):
    dx, dy, dz = position_error(position_a, position_b)
    return math.sqrt(dx**2 + dy**2 + dz**2)


# Tests:
if __name__ == "__main__":

    assert ned_to_enu(1, 2, -3) == (2, 1, 3)
    assert enu_to_ned(2, 1, 3) == (1, 2, -3)
    assert legacy_position_to_enu(1, 2, 3) == (2, 1, 3)
    assert legacy_velocity_to_enu(1, 2, -3) == (2, 1, 3)
    assert position_error((3, 4, 2), (1, 1, 2)) == (2, 3, 0)
    assert math.isclose(distance_3d((0, 0, 0), (3, 4, 0)), 5)
    assert math.isclose(yaw_ned_to_enu(0), math.pi / 2)

    print("All frame utility tests passed!")
