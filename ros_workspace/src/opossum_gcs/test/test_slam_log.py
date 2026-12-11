"""The child SLAM's debug log (flight_log.py), its mosaic files (slam_files.py) and what
slam_replay.py makes of a log. No ROS."""

import json
import math
import os
import sys

import cv2
import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))           # when opossum_gcs isn't installed

from opossum_gcs import flight_log, slam_replay as replay  # noqa: E402
from opossum_gcs.flight_log import FlightLog, as_list, read_jsonl  # noqa: E402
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


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def render(tex, R_wc, c):
    """The downward camera's picture of the textured ground (z = 0)."""
    A = np.array([[0.0, -RES, N_TOP], [RES, 0.0, E_LEFT], [0.0, 0.0, 1.0]])   # texture px -> N, E
    R_cw = R_wc.T
    G = np.column_stack([R_cw[:, 0], R_cw[:, 1], -R_cw @ c])
    return cv2.warpPerspective(tex, K @ G @ A, (W, H), flags=cv2.INTER_LINEAR)


def jpeg(gray, quality=85):
    return cv2.imencode('.jpg', gray, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()


def meta():
    return {'node': 'child_slam', 'drone': 'drone_1',
            'params': {'mosaic_resolution': 0.01, 'mosaic_max_px': 4000, 'mosaic_min_height': 0.3,
                       'prior_timeout': 0.5},
            'slam_params': {}, 'K': as_list(K), 'D': [0.0] * 5, 'image_size': [W, H],
            'r_body_cam': as_list(R_DOWN), 't_body_cam': [0.0, 0.0, 0.0], 'versions': {}}


def record(R_wc, c, prior, stamp, keyframe=True, tags=None):
    return {'stamp': stamp, 'encoding': 'jpeg',
            'prior': {'R_wc': as_list(prior[0]), 'c': as_list(prior[1])} if prior else None,
            'tags': tags,
            'telemetry': {'position': [0.0, 0.0, 1.0], 'position_age': 0.01,
                          'attitude': [0.0, 0.0, 0.0], 'attitude_age': 0.05},
            'proc_ms': 10.0, 'state': 'tracking', 'ok': True,
            'R_wc': as_list(R_wc), 'c': as_list(c), 'inliers': 200, 'matches': 250, 'landmarks': 1000,
            'features': 800, 'keyframe': keyframe, 'loop_closed': '', 'correction': 0.0,
            'tags_used': tags is not None, 'resets': 0, 'painted': True, 'forwarded': False}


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
    """The camera's JPEG bytes go to disk unchanged, and the replay decodes them to exactly
    the pixels the node gave the SLAM (cv2.imdecode with IMREAD_GRAYSCALE)."""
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
        node_saw = cv2.imdecode(np.frombuffer(d, np.uint8), cv2.IMREAD_GRAYSCALE)
        with open(tmp_path / 'meta.json', 'w') as f:
            json.dump(meta(), f)
        assert np.array_equal(replay.Log(str(tmp_path)).image({'image': name}), node_saw)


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


@pytest.fixture
def flight(tmp_path):
    """A logged flight north along E = 0 at 3 m. The SLAM's map started from a heading 30 deg
    off, so its poses are the truth turned by -30 deg; the priors (PX4) are the truth. The
    platform tags were in view for the first 5 frames."""
    tex = ground()
    log = FlightLog(str(tmp_path / 'flight'))
    log.meta(meta())
    log.event('flight_start', why='armed')
    for i in range(40):
        log.pose(kind='position', v=[0.0, 0.0, 3.0])
        if i % 5 == 0:
            log.pose(kind='attitude', v=[0.0, 0.0, 0.0])
    turn = rot_z(math.radians(-30.0))
    tags = {'ids': [2, 6], 'obj': [[0.0, 0.0, 0.0]] * 8, 'img': [[320.0, 240.0]] * 8}
    for i in range(25):
        c = np.array([-2.0 + 0.2 * i, 0.3 * math.sin(i / 3.0), -3.0])
        R_wc = rot_z(0.02 * i) @ R_DOWN
        log.frame(record(turn @ R_wc, turn @ c, (R_wc, c), 100.0 + i / 15.0, tags=tags if i < 5 else None),
                  encoded=jpeg(render(tex, R_wc, c), 95), ext='.jpg')
    log.close()
    return str(tmp_path / 'flight'), tex


def test_log_reads_tags_and_telemetry(flight):
    log = replay.Log(flight[0])
    obj, img = log.tags(log.frames[0])
    assert obj.shape == (8, 3) and img.shape == (8, 2) and obj.dtype == np.float64
    assert log.tags(log.frames[10]) is None
    assert log.age(log.frames[0]) == pytest.approx(0.05)


def test_align_recovers_the_heading_error(flight):
    log = replay.Log(flight[0])
    R, t, turned = replay.px4_fit(log)
    assert turned == pytest.approx(30.0, abs=0.1)
    assert np.allclose(t, 0.0, atol=1e-6)


def test_mosaic_from_a_log_lands_on_the_ground(flight, tmp_path):
    folder, tex = flight
    base = str(tmp_path / 'out')
    replay.mosaic(replay.Log(folder), base, align=True)
    img = cv2.imread(base + '.png', cv2.IMREAD_GRAYSCALE)
    m = json.load(open(base + '.json'))
    res, n0, e0 = m['metres_per_pixel'], m['top_left_north_m'], m['top_left_east_m']
    # The ground 1 m around (N 0, E 0), from the mosaic and from the texture, at 2 cm.
    n, e = np.mgrid[1.0:-1.0:-RES, -1.0:1.0:RES]
    mine = cv2.remap(img, ((e - e0) / res).astype(np.float32), ((n0 - n) / res).astype(np.float32), cv2.INTER_LINEAR)
    true = cv2.remap(tex, ((e - E_LEFT) / RES).astype(np.float32), ((N_TOP - n) / RES).astype(np.float32),
                     cv2.INTER_LINEAR)
    assert np.corrcoef(mine.ravel().astype(float), true.ravel().astype(float))[0, 1] > 0.9


def test_report_csv_and_video(flight, tmp_path, capsys):
    folder, _ = flight
    log = replay.Log(folder)
    replay.report(log)
    out = capsys.readouterr().out
    assert '25 frame records' in out and 'SLAM vs PX4' in out and 'headings disagree' in out
    assert '/drone_1/position: 40' in out and '/drone_1/attitude: 8' in out
    assert 'tags seen in 5 frames, used to set the pose in 5' in out and '2: 5, 6: 5' in out
    replay.write_csv(log, str(tmp_path / 'f.csv'))
    rows = (tmp_path / 'f.csv').read_text().splitlines()
    assert len(rows) == 26 and 'tag_ids' in rows[0] and 'telemetry_age_s' in rows[0]
    path = str(tmp_path / 'f.mp4')
    try:
        replay.video(log, path, align=True)
    except SystemExit as e:
        pytest.skip(str(e))                      # no mp4 encoder in this OpenCV
    cap = cv2.VideoCapture(path)
    assert int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) >= 25
