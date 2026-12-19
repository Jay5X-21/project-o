"""The child SLAM's debug log (flight_log.py) and its mosaic files (slam_files.py). No ROS."""

import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))           # when opossum_gcs isn't installed

from opossum_gcs import flight_log  # noqa: E402
from opossum_gcs.flight_log import FlightLog, read_jsonl  # noqa: E402
from opossum_gcs.slam_files import flight_name, log_name  # noqa: E402

K = np.array([[380.0, 0.0, 320.0], [0.0, 380.0, 240.0], [0.0, 0.0, 1.0]])
W, H = 640, 480
R_DOWN = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])   # camera_mount(0)
RES = 0.02                    # ground texture, metres per pixel
N_TOP, E_LEFT = 10.0, -10.0   # its top-left corner


def ground():
    rng = np.random.default_rng(1)
    tex = rng.integers(0, 255, (1000, 1000)).astype(np.uint8)
    return cv2.GaussianBlur(tex, (0, 0), 2.0)


def render(tex, R_wc, c):
    """The downward camera's picture of the textured ground (z = 0)."""
    A = np.array([[0.0, -RES, N_TOP], [RES, 0.0, E_LEFT], [0.0, 0.0, 1.0]])   # texture px -> N, E
    R_cw = R_wc.T
    G = np.column_stack([R_cw[:, 0], R_cw[:, 1], -R_cw @ c])
    return cv2.warpPerspective(tex, K @ G @ A, (W, H), flags=cv2.INTER_LINEAR)


def jpeg(gray, quality=85):
    return cv2.imencode('.jpg', gray, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()


def test_log_round_trip(tmp_path):
    log = FlightLog(str(tmp_path))
    log.meta({'node': 'child_slam'})
    log.event('flight_start', why='armed')
    log.pose(kind='position', v=[1.0, 2.0, 3.0])
    imgs = [np.random.default_rng(i).integers(0, 255, (48, 64)).astype(np.uint8) for i in range(5)]
    names = [log.frame({'stamp': float(i), 'state': 'waiting'}, img) for i, img in enumerate(imgs)]
    log.save_map(points=np.zeros((3, 3)))
    log.close()

    assert json.load(open(tmp_path / 'meta.json'))['node'] == 'child_slam'
    frames = read_jsonl(str(tmp_path / 'frames.jsonl'))
    assert [f['i'] for f in frames] == [1, 2, 3, 4, 5]
    for f, name, img in zip(frames, names, imgs):
        assert f['image'] == name and name.endswith('.png')
        assert np.array_equal(cv2.imread(str(tmp_path / name), cv2.IMREAD_UNCHANGED), img)   # lossless
    kinds = [e['kind'] for e in read_jsonl(str(tmp_path / 'events.jsonl'))]
    assert kinds[0] == 'flight_start' and kinds[-1] == 'log_closed'
    assert read_jsonl(str(tmp_path / 'poses.jsonl'))[0]['v'] == [1.0, 2.0, 3.0]
    assert np.load(tmp_path / 'map.npz')['points'].shape == (3, 3)
    assert not log.syncer.is_alive() and not log.thread.is_alive()


def test_jpeg_frames_are_kept_as_received(tmp_path):
    """The camera's JPEG bytes go to disk unchanged."""
    tex = ground()
    colour = cv2.cvtColor(render(tex, R_DOWN, np.array([0.0, 0.0, -1.0])), cv2.COLOR_GRAY2BGR)
    colour[:, :, 2] = 255 - colour[:, :, 2]            # a colour JPEG: the decode to grey matters
    data = [jpeg(render(tex, R_DOWN, np.array([0.1 * i, 0.0, -1.0]))) for i in range(3)] + [jpeg(colour)]
    log = FlightLog(str(tmp_path))
    names = [log.frame({'stamp': float(i)}, encoded=d, ext='.jpg') for i, d in enumerate(data)]
    log.close()
    assert log.images_written == 4 and log.bytes == sum(len(d) for d in data)
    for name, d in zip(names, data):
        assert name.endswith('.jpg') and (tmp_path / name).read_bytes() == d


def test_read_jsonl_survives_a_power_cut(tmp_path):
    path = tmp_path / 'frames.jsonl'
    path.write_bytes(b'{"i":1}\n{"i":2}\n{"i":3,"sta' + b'\0' * 4096)     # what ext4 leaves
    assert [r['i'] for r in read_jsonl(str(path))] == [1, 2]


def test_images_dropped_when_the_disk_falls_behind(tmp_path, monkeypatch):
    monkeypatch.setattr(flight_log, 'MAX_PENDING_IMAGES', 0)
    log = FlightLog(str(tmp_path))
    for i in range(12):
        assert log.frame({'stamp': float(i)}, encoded=b'\xff\xd8 not really a jpeg') is None
    log.close()
    assert log.images_dropped == 12 and log.images_written == 0
    assert len(read_jsonl(str(tmp_path / 'frames.jsonl'))) == 12             # the text is all kept
    warnings = [e for e in read_jsonl(str(tmp_path / 'events.jsonl')) if e['kind'] == 'warning']
    assert [w['text'].split(':')[1].split()[0] for w in warnings] == ['1', '10']


def test_flight_names_never_clash(tmp_path):
    t = 1765400000.0
    mosaics, logs = str(tmp_path / 'm'), str(tmp_path / 'l')
    a = flight_name(mosaics, t, logs)
    assert os.path.basename(a).startswith('mosaic_')
    assert flight_name(mosaics, t, logs, taken={a}) == a + '_2'        # still being written
    os.makedirs(os.path.join(logs, log_name(a)))                         # a flight with only a log
    assert flight_name(mosaics, t, logs) == a + '_2'
    os.makedirs(mosaics)
    open(a + '_2.png', 'w').close()
    assert flight_name(mosaics, t, logs) == a + '_3'
