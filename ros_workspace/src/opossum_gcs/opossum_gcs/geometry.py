"""Frame math shared by the vision and mission nodes.

Frames
------
local    Each drone's own PX4 local frame as the drone API reports it:
         x = North, y = East, z = Up (metres). Yaw follows PX4 NED:
         0 = North, positive clockwise.
ned      The same frame with z pointing Down. Used internally for rotations.
body     PX4 FRD body frame: x = Forward, y = Right, z = Down.
camera   OpenCV optical frame: x = image right, y = image down, z = out of lens.
platform Docking-platform frame. Same as an ArUco marker frame:
         x = marker right, y = marker top (toward the drones' nose), z = up.
"""

import math

import numpy as np


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def yaw_to_quaternion(yaw):
    """Quaternion (x, y, z, w) for a rotation of `yaw` about z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# ENU -> NED axes, and FRD -> FLU axes (both their own inverse)
_ENU_TO_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
_FRD_TO_FLU = np.diag([1.0, -1.0, -1.0])


def rpy_from_enu(x, y, z, w):
    """PX4 (roll, pitch, yaw) in NED/FRD from a MAVROS orientation (ENU/FLU quaternion),
    as the child's /attitude reports them."""
    r = _ENU_TO_NED @ quaternion_to_matrix(x, y, z, w) @ _FRD_TO_FLU
    return (math.atan2(r[2, 1], r[2, 2]),
            -math.asin(max(-1.0, min(1.0, r[2, 0]))),
            math.atan2(r[1, 0], r[0, 0]))
def rotation_to_quaternion(R):
    """Quaternion (x, y, z, w) of a rotation matrix."""
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    x = math.copysign(math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0, R[1, 0] - R[0, 1])
    return x, y, z, w


def camera_mount(camera_yaw_deg, offset_frd):
    """Rotation and translation of a downward-facing camera in the body frame.

    With camera_yaw_deg = 0 the camera looks straight down and the top of the
    image points toward the nose of the drone. A positive camera_yaw_deg turns
    the camera clockwise (seen from above) about the body z axis.
    offset_frd is the lens position relative to the PX4 position reference.
    """
    # Columns are the camera axes expressed in body FRD.
    r_down = np.array([[0.0, -1.0, 0.0],
                       [1.0, 0.0, 0.0],
                       [0.0, 0.0, 1.0]])
    r_body_cam = rot_z(math.radians(camera_yaw_deg)) @ r_down
    return r_body_cam, np.asarray(offset_frd, dtype=float)


class CameraToLocal:
    """Maps camera-frame points and directions into a drone's local frame."""

    def __init__(self, r_body_cam, t_body_cam, position_local, rpy):
        roll, pitch, yaw = rpy
        r_ned_body = rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)
        self.r_ned_cam = r_ned_body @ r_body_cam
        n, e, up = position_local
        self.t_ned_cam = np.array([n, e, -up]) + r_ned_body @ t_body_cam

    def point(self, p_cam):
        """Camera-frame point -> local (N, E, Up)."""
        p = self.r_ned_cam @ np.asarray(p_cam, dtype=float).reshape(3) + self.t_ned_cam
        return np.array([p[0], p[1], -p[2]])

    def heading(self, v_cam):
        """NED yaw of a camera-frame direction projected onto the ground."""
        v = self.r_ned_cam @ np.asarray(v_cam, dtype=float).reshape(3)
        return math.atan2(v[1], v[0])
