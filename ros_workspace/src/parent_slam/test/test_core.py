"""parent_slam's ROS-free parts. python3 -m pytest test (from the package folder)."""

import json
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'opossum_gcs'))   # when opossum_gcs isn't installed

from opossum_gcs.geometry import camera_mount  # noqa: E402
from opossum_gcs.mosaic import GroundMosaic  # noqa: E402
from opossum_gcs.slam_files import MosaicWriter, flight_name  # noqa: E402
from parent_slam.core import body_from_camera, camera_prior, intrinsics, to_gray  # noqa: E402

K = np.array([[380.0, 0.0, 320.0], [0.0, 380.0, 240.0], [0.0, 0.0, 1.0]])


def enu_yaw(yaw_enu):
    """MAVROS orientation (x, y, z, w) of a level drone with this ENU yaw (0 = nose East)."""
    return 0.0, 0.0, math.sin(yaw_enu / 2), math.cos(yaw_enu / 2)


def test_camera_straight_below_a_level_drone():
    r_bc, t_bc = camera_mount(0.0, [0.0, 0.0, 0.0])
    # MAVROS: 2 m East, 1 m North, 3 m Up, nose North (ENU yaw 90 deg).
    R_wc, c = camera_prior((2.0, 1.0, 3.0), enu_yaw(math.pi / 2), r_bc, t_bc)
    assert c == pytest.approx([1.0, 2.0, -3.0])          # NED, 3 m above the ground
    assert R_wc[:, 2] == pytest.approx([0.0, 0.0, 1.0])  # looking down
    assert R_wc[:, 0] == pytest.approx([0.0, 1.0, 0.0])  # image right = East (the drone's right)
    assert R_wc[:, 1] == pytest.approx([-1.0, 0.0, 0.0]) # image down = South (toward the tail)


def test_lens_offset_and_ground_height():
    r_bc, t_bc = camera_mount(0.0, [0.1, 0.0, 0.05])     # 10 cm forward, 5 cm below
    # Nose East (ENU yaw 0), local frame started 0.2 m above the ground.
    R_wc, c = camera_prior((0.0, 0.0, 1.0), enu_yaw(0.0), r_bc, t_bc, ground_up=-0.2)
    assert c == pytest.approx([0.0, 0.1, -1.15])
    R_wb, p = body_from_camera(R_wc, c, r_bc, t_bc)
    assert p == pytest.approx([0.0, 0.0, -1.2])
    assert math.atan2(R_wb[1, 0], R_wb[0, 0]) == pytest.approx(math.pi / 2)   # PX4 yaw: East


def test_images_without_cv_bridge():
    mono = np.arange(12, dtype=np.uint8).reshape(3, 4)
    padded = np.zeros((3, 6), np.uint8)
    padded[:, :4] = mono
    assert np.array_equal(to_gray('mono8', 3, 4, 6, padded.tobytes()), mono)

    rgb = np.zeros((2, 2, 3), np.uint8)
    rgb[..., 0] = 255                                     # pure red
    gray = to_gray('rgb8', 2, 2, 6, rgb.tobytes())
    assert gray.shape == (2, 2) and 70 < gray[0, 0] < 80  # 0.299 * 255

    deep = np.full((2, 2), 0x1234, '<u2')
    assert np.all(to_gray('16UC1', 2, 2, 4, deep.tobytes()) == 0x12)
    assert to_gray('yuv422', 2, 2, 4, bytes(8)) is None


def test_rectified_stream_has_no_distortion():
    _, D = intrinsics(K.reshape(-1).tolist(), [])
    assert np.all(D == 0.0) and len(D) == 5


def test_each_flight_gets_a_new_name(tmp_path):
    first = flight_name(str(tmp_path), 1_800_000_000.0)
    open(first + '.png', 'w').close()
    second = flight_name(str(tmp_path), 1_800_000_000.0)
    assert second != first and second.endswith('_2')
    assert os.path.basename(first).startswith('mosaic_')


def test_saved_mosaic_puts_the_ground_where_the_json_says(tmp_path):
    # A white dot straight below a camera 2 m over N 3, E -1.5 (level, nose North).
    r_bc, t_bc = camera_mount(0.0, [0.0, 0.0, 0.0])
    R_wc, c = camera_prior((-1.5, 3.0, 2.0), enu_yaw(math.pi / 2), r_bc, t_bc)
    img = np.full((480, 640), 60, np.uint8)
    img[236:245, 316:325] = 255
    mosaic = GroundMosaic(K, np.zeros(5), resolution=0.01)
    assert mosaic.add(img, R_wc, c)

    base = str(tmp_path / 'flight')
    writer = MosaicWriter()
    assert writer.save(base, mosaic, trail=[(3.0, -1.5), (3.1, -1.4)], here=(3.1, -1.4, 0.0),
                       meta={'takeoff': 'now'}, background=True)
    writer.wait()

    assert sorted(os.listdir(tmp_path)) == ['flight.json', 'flight.png', 'flight_track.jpg']
    meta = json.load(open(base + '.json'))
    assert meta['takeoff'] == 'now' and meta['keyframes_painted'] == 1

    import cv2
    saved = cv2.imread(base + '.png', cv2.IMREAD_GRAYSCALE)
    assert saved.shape[::-1] == tuple(meta['size_px'])
    rows, cols = np.nonzero(saved > 200)
    north = meta['top_left_north_m'] - rows.mean() * meta['metres_per_pixel']
    east = meta['top_left_east_m'] + cols.mean() * meta['metres_per_pixel']
    assert north == pytest.approx(3.0, abs=0.02)
    assert east == pytest.approx(-1.5, abs=0.02)


def test_autosave_skips_while_a_write_is_running(tmp_path):
    mosaic = GroundMosaic(K, np.zeros(5), resolution=0.01)
    r_bc, t_bc = camera_mount(0.0, [0.0, 0.0, 0.0])
    mosaic.add(np.full((480, 640), 90, np.uint8), *camera_prior((0.0, 0.0, 2.0), enu_yaw(0.0), r_bc, t_bc))

    import threading
    release = threading.Event()
    writer = MosaicWriter()
    real_write = writer._write
    writer._write = lambda *job: (release.wait(5.0), real_write(*job))

    base = str(tmp_path / 'f')
    assert writer.save(base, mosaic)                       # starts, then blocks
    assert not writer.save(base, mosaic)                   # busy: an autosave is skipped
    release.set()
    assert writer.save(base, mosaic, background=False)     # a final save waits its turn
    assert os.path.exists(base + '.png') and not any('.tmp' in f for f in os.listdir(tmp_path))
