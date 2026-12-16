"""The parts of parent_slam that need no ROS: the camera pose MAVROS implies, image
decoding, and writing a flight's mosaic to disk. Tested in test/test_core.py.

The SLAM itself is the child's: opossum_gcs/ground_slam.py (GroundSlam) and
opossum_gcs/mosaic.py (GroundMosaic), imported, not copied.
"""

import copy
import json
import math
import os
import threading
import time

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


# --------------------------------------------------------------- mosaic files

def flight_name(directory, start_wall):
    """Base path (no extension) for a flight's files, new for every flight:
    <directory>/mosaic_<takeoff date and time>, with _2, _3 ... if that is taken."""
    stem = 'mosaic_' + time.strftime('%Y-%m-%d_%H-%M-%S', time.localtime(start_wall))
    base = os.path.join(directory, stem)
    n = 2
    while any(os.path.exists(base + ext) for ext in ('.png', '.json', '_track.jpg')):
        base = os.path.join(directory, f'{stem}_{n}')
        n += 1
    return base


class MosaicWriter:
    """Writes a flight's mosaic in a background thread, so a slow PNG never holds up the SLAM.

    For a base path it writes
        <base>.png        the mosaic itself, 8-bit grey, north up, lossless
        <base>_track.jpg  the same with the flight path drawn on, shrunk to track_max_px
        <base>.json       where it is: metres per pixel and the local North / East of the
                          top-left pixel, plus whatever `meta` holds
    Each file is written under a temporary name first, so an autosave that is cut short
    never leaves a broken file behind.
    """

    def __init__(self, track_max_px=2000, log=None):
        self.track_max_px = track_max_px
        self.log = log or (lambda level, text: None)
        self.thread = None

    def busy(self):
        return self.thread is not None and self.thread.is_alive()

    def wait(self):
        if self.thread is not None:
            self.thread.join()

    def save(self, base, mosaic, trail=(), here=None, meta=None, background=True):
        """Snapshot the mosaic now and write it. With background, returns False (and writes
        nothing) if the previous write is still running."""
        if self.busy():
            if background:
                return False
            self.wait()
        snap = copy.copy(mosaic)
        snap.img = mosaic.img.copy()
        snap.score = None
        job = (base, snap, list(trail), here, dict(meta or {}))
        if background:
            self.thread = threading.Thread(target=self._write, args=job, daemon=False)
            self.thread.start()
        else:
            self._write(*job)
        return True

    def _write(self, base, snap, trail, here, meta):
        try:
            os.makedirs(os.path.dirname(base) or '.', exist_ok=True)
            _atomic(base + '.png', lambda tmp: cv2.imwrite(tmp, snap.img))
            track = snap.render(trail, here, self.track_max_px)
            _atomic(base + '_track.jpg', lambda tmp: cv2.imwrite(tmp, track, [cv2.IMWRITE_JPEG_QUALITY, 90]))
            rows, cols = snap.img.shape
            meta.update({
                'image': os.path.basename(base + '.png'),
                'metres_per_pixel': snap.res,
                'size_px': [cols, rows],
                'top_left_north_m': round(snap.n0, 4),
                'top_left_east_m': round(snap.e0, 4),
                'pixel_to_local': 'north = top_left_north_m - row * metres_per_pixel; '
                                  'east = top_left_east_m + column * metres_per_pixel',
                'keyframes_painted': snap.frames,
                'saved': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
            })

            def dump(tmp):
                with open(tmp, 'w') as f:
                    json.dump(meta, f, indent=2)
                return True
            _atomic(base + '.json', dump)
            self.log('info', f'Saved {base}.png ({snap.describe()})')
        except Exception as e:      # a full disk must not take the SLAM down
            self.log('error', f'Could not save {base}.png: {e}')


def _atomic(path, write):
    root, ext = os.path.splitext(path)
    tmp = f'{root}.tmp{ext}'        # keep the extension: cv2.imwrite picks the format by it
    if not write(tmp):
        raise OSError(f'writing {tmp} failed')
    _fsync(tmp)                     # on disk before the rename: a power cut then leaves the old
    os.replace(tmp, path)           # file or the new one, not an empty one (ext4 does that)
    _fsync(os.path.dirname(path) or '.')


def _fsync(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def heading(R_wb):
    """PX4 yaw (clockwise from North) of a body rotation in NED."""
    return math.atan2(R_wb[1, 0], R_wb[0, 0])
