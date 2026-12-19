"""The parts of parent_slam that need no ROS: the camera pose MAVROS implies and image
decoding. Tested in test/test_core.py.

The rest is the child's, imported, not copied: the SLAM (opossum_gcs/ground_slam.py), the
mosaic (opossum_gcs/mosaic.py), writing it to disk (opossum_gcs/slam_files.py) and the
debug log (opossum_gcs/flight_log.py).
"""

import math

import cv2
import numpy as np

from opossum_gcs.geometry import CameraToLocal, rpy_from_enu


# ---------------------------------------------------------------- pose

def local_from_enu(x, y, z):
    """MAVROS local position (East, North, Up) -> the drone API's local frame (North, East, Up)."""
    return y, x, z


def camera_prior(position_enu, orientation_xyzw, r_body_cam, t_body_cam, ground_up=0.0):
    """Camera pose in the SLAM's world from a MAVROS local pose -> (R_wc, c).

    The SLAM's world is NED with the ground at z = 0 (ground_slam.py), so c[2] is minus
    the camera's height above the ground. ground_up is the Up of the ground in the local
    frame: 0 when PX4 started its local frame on the ground.
    """
    north, east, up = local_from_enu(*position_enu)
    tf = CameraToLocal(r_body_cam, t_body_cam, (north, east, up - ground_up),
                       rpy_from_enu(*orientation_xyzw))
    return tf.r_ned_cam, tf.t_ned_cam


def body_from_camera(R_wc, c, r_body_cam, t_body_cam):
    """Flight controller pose (R_wb, position NED) from a camera pose."""
    R_wb = R_wc @ r_body_cam.T
    return R_wb, c - R_wb @ t_body_cam


# --------------------------------------------------------------- images

def to_gray(encoding, height, width, step, data, big_endian=False):
    """8-bit grey image from a sensor_msgs/Image's fields (no cv_bridge: it often clashes
    with the Jetson's own OpenCV build). None for encodings it doesn't know."""
    enc = encoding.lower()
    try:
        buf = np.frombuffer(data, np.uint8)      # bytes, or rclpy's array.array('B'): no copy
    except TypeError:
        buf = np.asarray(data, np.uint8)
    rows = buf[:height * step].reshape(height, step)

    if enc in ('mono8', '8uc1'):
        return np.ascontiguousarray(rows[:, :width])

    if enc in ('mono16', '16uc1'):
        img = rows[:, :2 * width].copy().view('>u2' if big_endian else '<u2')
        return (img >> 8).astype(np.uint8)

    channels = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4}.get(enc)
    if channels is None:
        return None
    img = np.ascontiguousarray(rows[:, :channels * width]).reshape(height, width, channels)
    code = {'bgr8': cv2.COLOR_BGR2GRAY, 'rgb8': cv2.COLOR_RGB2GRAY,
            'bgra8': cv2.COLOR_BGRA2GRAY, 'rgba8': cv2.COLOR_RGBA2GRAY}[enc]
    return cv2.cvtColor(img, code)


def intrinsics(k, d):
    """K, D from a CameraInfo's k and d. The RealSense's rectified streams have no D."""
    K = np.array(k, dtype=np.float64).reshape(3, 3)
    D = np.array(d, dtype=np.float64).reshape(-1)
    return K, (D if len(D) else np.zeros(5))


def heading(R_wb):
    """PX4 yaw (clockwise from North) of a body rotation in NED."""
    return math.atan2(R_wb[1, 0], R_wb[0, 0])
