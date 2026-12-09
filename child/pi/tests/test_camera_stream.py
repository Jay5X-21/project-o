"""Camera streamer tests, against camera_bridge's own receiver. Run from child/pi:
python3 -m pytest tests  (the JPEG test needs numpy, simplejpeg and opencv-python)."""
import os
import socket
import sys
import time

import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'ros_workspace', 'src', 'camera_bridge', 'camera_bridge'))
import opossum_camera as cam  # noqa: E402
import stream_receiver  # noqa: E402


def test_header_matches_the_receiver():
    assert cam.HEADER.format == stream_receiver.HEADER.format
    assert (cam.MAGIC, cam.VERSION, cam.FLAG_GRAYSCALE) == (
        stream_receiver.MAGIC, stream_receiver.VERSION, stream_receiver.FLAG_GRAYSCALE)


def test_frames_arrive_whole_and_stamped_at_capture():
    rx = stream_receiver.StreamReceiver(0, '127.0.0.1')
    port = rx.sock.getsockname()[1]
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sender = cam.FrameSender(tx, ('127.0.0.1', port), 3, 640, 480, grayscale=True)
    try:
        frames = [os.urandom(n) for n in (1, 1400, 1401, 45_000)]
        for i, jpeg in enumerate(frames):
            capture_ns = time.monotonic_ns() - 30_000_000       # captured 30 ms ago
            ok, spent = sender.send(jpeg, capture_ns, 77, -61)
            assert ok and spent < 0.5
            got = rx.receive(timeout=1.0)
            assert got.jpeg == jpeg and got.frame_id == i and got.lost_before == 0
            assert (got.device_id, got.width, got.height, got.quality, got.rssi, got.grayscale) == \
                (3, 640, 480, 77, -61, True)
            assert got.received - got.stamp == pytest.approx(0.030, abs=0.010)
    finally:
        tx.close()
        rx.close()


def test_quality_control_steps():
    q = cam.QualityControl(80, 40, 90)
    assert q.update(0.2, 0.0) == 76          # dropping frames: down fast
    assert q.update(0.0, 0.3) == 72          # sends stalling: down
    assert q.update(0.05, 0.1) == 72         # in between: hold
    assert q.update(0.0, 0.0) == 73          # room: up slowly
    for _ in range(30):
        q.update(0.0, 0.0)
    assert q.quality == 90
    for _ in range(30):
        q.update(0.5, 0.0)
    assert q.quality == 40
    fixed = cam.QualityControl(80, 40, 90, adaptive=False)
    assert fixed.update(0.5, 0.5) == 80


def test_yuv420_planes_with_row_padding_encode_to_the_right_picture():
    np = pytest.importorskip('numpy')
    simplejpeg = pytest.importorskip('simplejpeg')
    cv2 = pytest.importorskip('cv2')
    width, height, stride = 64, 48, 96                  # rows padded, as the ISP may do
    # A known picture: left half dark red, right half light blue (BGR as cv2 sees it)
    bgr = np.zeros((height, width, 3), np.uint8)
    bgr[:, :width // 2] = (40, 40, 200)
    bgr[:, width // 2:] = (230, 180, 120)
    i420 = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420)   # (h * 3/2, w), planar Y, U, V
    padded = np.zeros((height * 3 // 2, stride), np.uint8)
    padded[:height, :width] = i420[:height]
    u = i420[height:height + height // 4].reshape(height // 2, width // 2)
    v = i420[height + height // 4:].reshape(height // 2, width // 2)
    chroma = padded[height:].reshape(height, stride // 2)
    chroma[:height // 2, :width // 2] = u
    chroma[height // 2:, :width // 2] = v

    y_plane, u_plane, v_plane = cam.yuv420_planes(padded, width, height)
    assert y_plane.shape == (height, width) and u_plane.shape == v_plane.shape == (height // 2, width // 2)
    jpeg = simplejpeg.encode_jpeg_yuv_planes(y_plane, u_plane, v_plane, quality=95)
    # Same bytes as from unpadded planes: the stride is handled
    assert jpeg == simplejpeg.encode_jpeg_yuv_planes(i420[:height], u, v, quality=95)
    # and the colours are where they belong (U and V not swapped). The exact values are off by the
    # range mismatch between OpenCV's limited-range I420 and JPEG's full range; the Pi asks for Sycc.
    decoded = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR).astype(int)
    left, right = decoded[8:-8, 4:width // 2 - 4].mean((0, 1)), decoded[8:-8, width // 2 + 4:-4].mean((0, 1))
    assert left[2] > left[0] + 100 and right[0] > right[2] + 60      # red left, blue right (BGR)

    grey = simplejpeg.encode_jpeg(np.ascontiguousarray(y_plane)[:, :, None], quality=95, colorspace='GRAY')
    decoded = cv2.imdecode(np.frombuffer(grey, np.uint8), cv2.IMREAD_GRAYSCALE)
    assert np.abs(decoded.astype(int) - y_plane.astype(int)).mean() < 3


def test_wifi_rssi_is_zero_without_wireless(tmp_path, monkeypatch):
    assert cam.wifi_rssi('no-such-interface') == 0
