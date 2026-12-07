"""
Our goal: Convert coordinates between PX4 and ROS 2, and perform basic
position and angle calculations.

Project Opossum - Coordinate Frame Utilities

Coordinate conventions:
    NED: North, East, Down (PX4)
    ENU: East, North, Up (ROS)
    NEU: North, East, Up (Vision and SLAM)
    Legacy (older) position: North, East, Up
    Legacy (older) velocity: North, East, Down

Vision and SLAM coordinate conventions are based on
opossum_gcs/geometry.py.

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


# Convert NEU coordinates to PX4 NED
def neu_to_ned(x, y, z):
    return (x, y, -z)


# Convert PX4 NED coordinates to NEU
def ned_to_neu(x, y, z):
    return (x, y, -z)


# Convert NEU coordinates to ROS ENU
def neu_to_enu(x, y, z):
    return (y, x, z)


# Convert ROS ENU coordinates to NEU
def enu_to_neu(x, y, z):
    return (y, x, z)


# Convert existing firmware position to ENU
def legacy_position_to_enu(x, y, z_up):
    return neu_to_enu(x, y, z_up)


# Convert existing firmware velocity to ENU
def legacy_velocity_to_enu(vx, vy, vz_down):
    return ned_to_enu(vx, vy, vz_down)


# Keep angles between -pi and pi
def normalize_angle(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


# Convert yaw between NED and ENU
def yaw_ned_to_enu(yaw_ned):
    return normalize_angle(math.pi / 2 - yaw_ned)


def yaw_enu_to_ned(yaw_enu):
    return normalize_angle(math.pi / 2 - yaw_enu)


# Calculate displacement from current to target in the same frame
def position_error(target, current):
    dx = target[0] - current[0]
    dy = target[1] - current[1]
    dz = target[2] - current[2]

    return (dx, dy, dz)


# Calculate distance between two positions
def distance_3d(position_a, position_b):
    dx, dy, dz = position_error(position_a, position_b)

    return math.sqrt(dx**2 + dy**2 + dz**2)


# Calculate displacement from the child to the detected platform.
# Both positions must be recent and in the same drone's local NEU frame.
def platform_position_error(platform_pose, child_position, child_id):
    expected_frame = f'drone_{child_id}/local'

    if platform_pose.header.frame_id != expected_frame:
        raise ValueError("Platform and child positions must share a local frame")

    target = (platform_pose.pose.position.x, platform_pose.pose.position.y, platform_pose.pose.position.z)

    current = (child_position.x, child_position.y, child_position.z)

    return position_error(target, current)


# Tests:
if __name__ == "__main__":

    assert ned_to_enu(1, 2, -3) == (2, 1, 3)
    assert enu_to_ned(2, 1, 3) == (1, 2, -3)

    assert neu_to_ned(1, 2, 3) == (1, 2, -3)
    assert ned_to_neu(1, 2, -3) == (1, 2, 3)

    assert neu_to_enu(1, 2, 3) == (2, 1, 3)
    assert enu_to_neu(2, 1, 3) == (1, 2, 3)

    assert legacy_position_to_enu(1, 2, 3) == (2, 1, 3)
    assert legacy_velocity_to_enu(1, 2, -3) == (2, 1, 3)

    assert position_error((3, 4, 2), (1, 1, 2)) == (2, 3, 0)
    assert math.isclose(distance_3d((0, 0, 0), (3, 4, 0)), 5)
    assert math.isclose(yaw_ned_to_enu(0), math.pi / 2)

    print("All frame utility tests passed!")