
"""
Project Opossum - Relative Pose Utilities

Uses 4x4 homogeneous transformations.

Convention:
T_AB transforms coordinates from frame B into frame A.

All translations are in meters.
"""

import math
import numpy as np


# Create a 4x4 transformation matrix
def make_transform(rotation, translation):
    R = np.asarray(rotation, dtype=float)
    p = np.asarray(translation, dtype=float)

    if R.shape != (3, 3) or p.shape != (3,):
        raise ValueError("Expected 3x3 rotation and 3D translation")

    if not np.allclose(R.T @ R, np.eye(3), atol=1e-6):
        raise ValueError("Rotation matrix must be orthogonal")

    if not np.isclose(np.linalg.det(R), 1.0, atol=1e-6):
        raise ValueError("Rotation matrix must have determinant +1")

    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p

    return T


# Create a rotation matrix from yaw
def yaw_to_rotation(yaw):
    c = math.cos(yaw)
    s = math.sin(yaw)

    return np.array([
        [c, -s, 0],
        [s,  c, 0],
        [0,  0, 1]
    ])


# Invert a homogeneous transformation
def invert_transform(T):
    T = np.asarray(T, dtype=float)

    R = T[:3, :3]
    p = T[:3, 3]

    T_inv = np.eye(4)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ p

    return T_inv


# Combine transformations
def compose_transforms(T_A_B, T_B_C):
    return np.asarray(T_A_B) @ np.asarray(T_B_C)


# Calculate a relative pose
def relative_pose(T_world_child, T_world_target):
    
    # Return the target's pose expressed in the child drone's coordinate frame.
    # Requires both poses to share the same world frame.
    
    T_child_world = invert_transform(T_world_child)

    return compose_transforms(T_child_world, T_world_target)


# Transform a 3D point
def transform_point(T_A_B, point_B):
    point = np.asarray(point_B, dtype=float)

    if point.shape != (3,):
        raise ValueError("Expected a 3D point")

    point_h = np.append(point, 1.0)
    result = np.asarray(T_A_B) @ point_h

    return result[:3]


# Get translation from a transform
def get_position(T):
    return np.asarray(T)[:3, 3].copy()


# Get horizontal yaw from a transform
def get_yaw(T):
    R = np.asarray(T)[:3, :3]
    return math.atan2(R[1, 0], R[0, 0])


# Local tests
if __name__ == "__main__":

    R_child = yaw_to_rotation(0)
    R_parent = yaw_to_rotation(math.pi / 2)

    T_world_child = make_transform(R_child, [1, 2, 1])

    T_world_parent = make_transform(R_parent, [3, 4, 2])

    T_child_parent = relative_pose(T_world_child, T_world_parent)

    print("Parent relative position:", get_position(T_child_parent))

    print("Parent relative yaw:", get_yaw(T_child_parent))

    assert np.allclose(get_position(T_child_parent), [2, 2, 1])

    assert np.isclose(get_yaw(T_child_parent), math.pi / 2)

    I = compose_transforms(T_world_child, invert_transform(T_world_child))

    assert np.allclose(I, np.eye(4))

    print("All relative pose tests passed!")
