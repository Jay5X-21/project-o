#!/usr/bin/env python3
"""Offline test of the ground SLAM (opossum_gcs/ground_slam.py), no ROS.

Renders what the child's camera would see on a mission-like flight: textured
ground, the parent's platform with its tags (layout from gcs.yaml), the real
calibration's distortion, sensor noise and JPEG. A simulated flight
controller supplies the same prior the ROS node gets (attitude, drifting
position, rangefinder height). Prints the SLAM's error against ground truth.

    python3 ros_workspace/tools/slam_sim.py              # full run
    python3 ros_workspace/tools/slam_sim.py --no-tags    # ignore the platform tags
    python3 ros_workspace/tools/slam_sim.py --no-loop    # no loop closure at all
    python3 ros_workspace/tools/slam_sim.py --show       # watch it
    python3 ros_workspace/tools/slam_sim.py --plot out.png
    python3 ros_workspace/tools/slam_sim.py --mosaic mosaic.png   # stitched ground picture
    python3 ros_workspace/tools/slam_sim.py --set n_features=600 --set ransac_px=2.0
"""

import argparse
import math
import os
import sys
import time
import warnings

import cv2
import numpy as np
import yaml

# numpy on macOS (Accelerate BLAS) warns about divide-by-zero in matmul on clean data.
warnings.filterwarnings('ignore', message='.*encountered in matmul')

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..', 'src', 'opossum_gcs')
sys.path.insert(0, PKG)
from opossum_gcs import aruco  # noqa: E402
from opossum_gcs.geometry import CameraToLocal, camera_mount, rot_x, rot_y, rot_z  # noqa: E402
from opossum_gcs.ground_slam import GroundSlam, SlamParams, _PLATFORM_TO_NED  # noqa: E402
from opossum_gcs.mosaic import GroundMosaic  # noqa: E402

FPS = 25.0
W, H = 640, 480
MARGIN = 100                 # render margin so distortion never pulls in black edges
GROUND_SIZE = 9.0            # metres of textured ground, centred on the platform
GROUND_RES = 0.0015          # metres per texture pixel at full resolution
PLATE_RES = 0.00025
PARENT_YAW = math.radians(20.0)


def load_config():
    with open(os.path.join(PKG, 'config', 'gcs.yaml')) as f:
        p = yaml.safe_load(f)['child_vision']['ros__parameters']
    calib = p['calibration_file']
    if not os.path.isabs(calib):
        calib = os.path.join(PKG, 'config', calib)
    K, D = aruco.load_calibration(calib)
    return p, K, D


# ----------------------------------------------------------------- scene

def make_ground(rng):
    """Multi-scale noise plus blobs, strokes and specks: roughly a lawn with
    leaves and dirt. Returns a pyramid, finest first."""
    n = int(GROUND_SIZE / GROUND_RES)
    tex = np.zeros((n, n), np.float32)
    for cells, weight in [(12, 0.5), (40, 0.4), (150, 0.35), (600, 0.3), (2400, 0.25)]:
        noise = rng.random((cells, cells)).astype(np.float32)
        tex += weight * cv2.resize(noise, (n, n), interpolation=cv2.INTER_CUBIC)
    tex = (tex - tex.min()) / (tex.max() - tex.min()) * 140 + 50
    tex = tex.astype(np.uint8)
    for _ in range(9000):
        x, y = rng.integers(0, n, 2)
        g = int(rng.integers(0, 256))
        kind = rng.random()
        if kind < 0.45:
            ax = rng.integers(4, 40, 2)
            cv2.ellipse(tex, (int(x), int(y)), (int(ax[0]), int(ax[1])),
                        float(rng.uniform(0, 180)), 0, 360, g, -1)
        elif kind < 0.8:
            d = rng.integers(-60, 60, 2)
            cv2.line(tex, (int(x), int(y)), (int(x + d[0]), int(y + d[1])), g, int(rng.integers(2, 8)))
        else:
            s = rng.integers(5, 30, 2)
            cv2.rectangle(tex, (int(x), int(y)), (int(x + s[0]), int(y + s[1])), g, -1)
    tex = cv2.GaussianBlur(tex, (0, 0), 0.8)
    pyramid = [tex]
    for _ in range(4):
        pyramid.append(cv2.pyrDown(pyramid[-1]))
    return pyramid


def make_plate(p):
    """Platform top in platform-frame texture pixels, with the tags as configured."""
    half = SlamParams.platform_half_size
    n = int(2 * half / PLATE_RES)
    plate = np.full((n, n), 215, np.uint8)
    cv2.circle(plate, (n // 2, n // 2), int(0.012 / PLATE_RES), 40, -1)    # latch
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, p['dictionary']))
    layout = aruco.platform_layout(p['platform_marker_ids'], p['platform_marker_offset'],
                                   p['platform_marker_rotations_deg'])
    size = p['platform_marker_size']
    side = 240
    for marker_id, (center, rotation) in layout.items():
        if hasattr(cv2.aruco, 'generateImageMarker'):
            img = cv2.aruco.generateImageMarker(dictionary, marker_id, side)
        else:
            img = cv2.aruco.drawMarker(dictionary, marker_id, side)
        corners = aruco.marker_corners(size, center, rotation)[:, :2]
        dst = np.float32([plate_pixel(x, y, half) for x, y in corners])
        src = np.float32([[0, 0], [side, 0], [side, side], [0, side]])
        M = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(img, M, (n, n), flags=cv2.INTER_AREA, borderValue=0)
        inside = cv2.warpPerspective(np.full_like(img, 255), M, (n, n), borderValue=0) > 127
        plate[inside] = warped[inside]
    return plate, layout


def plate_pixel(x, y, half):
    return (x + half) / PLATE_RES, (half - y) / PLATE_RES


class Renderer:

    def __init__(self, K, D, ground, plate, R_wp, t_wp):
        self.K, self.D = K, D
        self.ground, self.plate = ground, plate
        self.R_wp, self.t_wp = R_wp, t_wp
        self.Kbig = K.copy()
        self.Kbig[0, 2] += MARGIN
        self.Kbig[1, 2] += MARGIN
        self.size = (W + 2 * MARGIN, H + 2 * MARGIN)
        # distorted output pixel -> pixel of the ideal (pinhole) render
        grid = np.stack(np.meshgrid(np.arange(W), np.arange(H)), -1).reshape(-1, 1, 2).astype(np.float64)
        und = cv2.undistortPoints(grid, K, D, P=self.Kbig).reshape(H, W, 2).astype(np.float32)
        self.map_x, self.map_y = und[..., 0], und[..., 1]
        half = SlamParams.platform_half_size
        self.A_plate = np.array([[PLATE_RES, 0, -half], [0, -PLATE_RES, half], [0, 0, 1]])
        self.plate_mask = np.full(plate.shape, 255, np.uint8)

    def render(self, R_wc, c, rng, noise=2.0, jpeg=80):
        R_cw = R_wc.T
        t_cw = -R_cw @ c
        # Ground (z = 0): pick the pyramid level closest to the image's ground resolution.
        px = -c[2] / self.K[0, 0]
        level = int(np.clip(math.floor(math.log2(max(px / GROUND_RES, 1.0))), 0, len(self.ground) - 1))
        res = GROUND_RES * 2 ** level
        A = np.array([[0, res, -GROUND_SIZE / 2], [res, 0, -GROUND_SIZE / 2], [0, 0, 1]])  # col->E, row->N
        Hg = self.Kbig @ np.column_stack([R_cw[:, 0], R_cw[:, 1], t_cw]) @ A
        img = cv2.warpPerspective(self.ground[level], Hg, self.size, flags=cv2.INTER_LINEAR, borderValue=90)
        # Platform top, drawn over the ground
        R_cp = R_cw @ self.R_wp
        t_cp = R_cw @ self.t_wp + t_cw
        if t_cp[2] > 0:
            Hp = self.Kbig @ np.column_stack([R_cp[:, 0], R_cp[:, 1], t_cp]) @ self.A_plate
            top = cv2.warpPerspective(self.plate, Hp, self.size, flags=cv2.INTER_AREA)
            mask = cv2.warpPerspective(self.plate_mask, Hp, self.size, flags=cv2.INTER_LINEAR) > 127
            img[mask] = top[mask]
        img = cv2.remap(img, self.map_x, self.map_y, cv2.INTER_LINEAR)
        img = np.clip(img + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, jpeg])
        return cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)


# ------------------------------------------------------------ trajectory

def mission(platform_height):
    """Waypoints (t, N, E, height above ground, yaw deg) of a child sortie:
    climb off the platform, search a box, come back and descend onto it."""
    top = platform_height
    pts = [(0.0, 0.0, top + 0.12, 0.0), (0.0, 0.0, top + 0.12, 0.0),
           (0.0, 0.0, top + 1.0, 0.0),
           (1.0, 0.0, top + 1.0, 0.0), (1.0, -1.2, top + 1.0, 0.0),
           (1.0, -1.2, top + 1.0, 90.0), (1.0, 1.2, top + 1.0, 90.0),
           (1.7, 1.2, top + 1.0, 90.0), (1.7, -1.2, top + 1.0, 90.0),
           (2.4, -1.2, top + 1.0, 90.0), (2.4, 1.2, top + 1.0, 0.0),
           (0.0, 1.2, top + 1.0, 0.0), (0.0, 0.0, top + 1.0, 0.0),
           (0.0, 0.0, top + 0.35, 0.0), (0.0, 0.0, top + 0.35, 0.0)]
    speed, climb, turn = 0.5, 0.3, 45.0
    t, out = 0.0, [(0.0,) + pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        dt = max(d / speed, abs(b[2] - a[2]) / climb, abs(b[3] - a[3]) / turn, 1.5)
        t += dt
        out.append((t,) + b)
    return np.array(out)


def sample(wps, fps):
    t = np.arange(0.0, wps[-1, 0], 1.0 / fps)
    cols = [np.interp(t, wps[:, 0], wps[:, i]) for i in range(1, 5)]
    path = np.stack(cols, 1)
    # Smooth the corners like a position controller would (~0.6 s)
    k = int(0.6 * fps) | 1
    pad = np.pad(path, ((k // 2, k // 2), (0, 0)), mode='edge')
    kernel = np.ones(k) / k
    path = np.stack([np.convolve(pad[:, i], kernel, mode='valid') for i in range(4)], 1)
    return t, path


def attitudes(t, path, rng):
    """Roll/pitch from the horizontal acceleration (as a multirotor tilts to
    accelerate) plus a little wobble."""
    dt = t[1] - t[0]
    acc = np.gradient(np.gradient(path[:, :2], dt, axis=0), dt, axis=0)
    yaw = np.radians(path[:, 3])
    a_fwd = np.cos(yaw) * acc[:, 0] + np.sin(yaw) * acc[:, 1]
    a_right = -np.sin(yaw) * acc[:, 0] + np.cos(yaw) * acc[:, 1]
    phase = rng.uniform(0, 2 * np.pi, 2)
    roll = np.arctan(a_right / 9.81) + np.radians(1.0) * np.sin(2 * np.pi * 1.3 * t + phase[0])
    pitch = -np.arctan(a_fwd / 9.81) + np.radians(1.0) * np.sin(2 * np.pi * 1.1 * t + phase[1])
    return np.stack([roll, pitch, yaw], 1)


# -------------------------------------------------------------------- run

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--no-tags', action='store_true', help='do not give the SLAM the platform tags')
    ap.add_argument('--no-loop', action='store_true', help='no tags and no map loop closure')
    ap.add_argument('--show', action='store_true', help='show the camera view')
    ap.add_argument('--plot', default='', help='save a trajectory plot (needs matplotlib)')
    ap.add_argument('--mosaic', default='', help='save the ground mosaic built from the keyframes')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--noise', type=float, default=2.0, help='image noise, grey levels')
    ap.add_argument('--drift', type=float, default=0.02, help='flight controller position drift, m/sqrt(s)')
    ap.add_argument('--set', action='append', default=[], metavar='NAME=VALUE',
                    help='override a SlamParams field (repeatable)')
    args = ap.parse_args()

    rng = np.random.default_rng(args.seed)
    p, K, D = load_config()
    params = SlamParams()
    for item in args.set:
        name, value = item.split('=', 1)
        setattr(params, name, type(getattr(params, name))(value))
    if args.no_loop:
        params.loop_every = 0
    ph = params.platform_height

    print('Building the scene...')
    ground = make_ground(rng)
    plate, layout = make_plate(p)
    R_wp = rot_z(PARENT_YAW) @ _PLATFORM_TO_NED
    t_wp = np.array([0.0, 0.0, -ph])
    renderer = Renderer(K, D, ground, plate, R_wp, t_wp)
    detector = aruco.ArucoDetector(p['dictionary'])
    r_body_cam, t_body_cam = camera_mount(p['camera_yaw_deg'], p['camera_offset'])

    t, path = sample(mission(ph), FPS)
    rpy = attitudes(t, path, rng)
    slam = GroundSlam(K, D, params)
    mosaic = GroundMosaic(K, D) if args.mosaic else None

    drift = np.zeros(2)
    log, times = [], []
    for i in range(len(t)):
        n, e, h_true = path[i, :3]
        R_wb = rot_z(rpy[i, 2]) @ rot_y(rpy[i, 1]) @ rot_x(rpy[i, 0])
        R_wc = R_wb @ r_body_cam
        c = np.array([n, e, -h_true]) + R_wb @ t_body_cam
        gray = renderer.render(R_wc, c, rng, noise=args.noise)

        # Flight controller: drifting position, rangefinder height above whatever
        # is below (the platform top when over it), attitude 2 frames late.
        drift += rng.normal(0, args.drift / math.sqrt(FPS), 2)
        on_plate = np.max(np.abs(((np.array([n, e, 0.0]) - t_wp) @ R_wp)[:2])) < params.platform_half_size
        h_fc = h_true - (ph if on_plate else 0.0) + rng.normal(0, 0.01)
        j = max(i - 2, 0)
        rpy_fc = rpy[j] + rng.normal(0, math.radians(0.5), 3)
        prior_tf = CameraToLocal(r_body_cam, t_body_cam, (n + drift[0], e + drift[1], h_fc), rpy_fc)
        prior = (prior_tf.r_ned_cam, prior_tf.t_ned_cam)

        tags = None
        if not (args.no_tags or args.no_loop):
            pts = aruco.platform_points(detector.detect(gray), layout, p['platform_marker_size'])
            if pts is not None:
                tags = pts[:2]

        t0 = time.perf_counter()
        res = slam.process(gray, t[i], prior=prior, tags=tags)
        times.append(time.perf_counter() - t0)
        if mosaic is not None and res.ok and res.keyframe:
            mosaic.add(gray, res.R_wc, res.c)

        err = np.linalg.norm(res.c[:2] - c[:2]) if res.ok else np.nan
        herr = (-res.c[2]) - (-c[2]) if res.ok else np.nan
        log.append((t[i], c[0], c[1], -c[2], *(res.c if res.ok else (np.nan,) * 3), err, herr,
                    res.inliers, res.landmarks, res.state == 'tracking'))
        if res.loop_closed:
            print(f'  t={t[i]:5.1f}s loop closed ({res.loop_closed}), moved {res.correction * 100:.1f} cm')

        if args.show:
            view = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            for u, v in res.inlier_uv.astype(int):
                cv2.circle(view, (int(u), int(v)), 3, (0, 220, 0), 1)
            for u, v in res.new_uv.astype(int):
                cv2.circle(view, (int(u), int(v)), 2, (255, 120, 0), -1)
            cv2.putText(view, f'{res.state} inl={res.inliers} map={res.landmarks} err={err * 100:.1f}cm',
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            cv2.imshow('slam_sim', view)
            if cv2.waitKey(1) == 27:
                break

    log = np.array(log, dtype=float)
    err, herr, tracked = log[:, 7], log[:, 8], log[:, 11].astype(bool)
    started = np.argmax(~np.isnan(err))
    flown = np.nansum(np.linalg.norm(np.diff(log[:, 1:3], axis=0), axis=1))
    tail = log[:, 0] > log[-1, 0] - 2.0
    print()
    print(f'frames            {len(log)} ({log[-1, 0]:.0f} s, {flown:.1f} m flown)')
    print(f'started mapping   t={log[started, 0]:.1f} s at {log[started, 3]:.2f} m')
    print(f'tracked           {100 * tracked[started:].mean():.1f}% of frames after start')
    print(f'horizontal error  mean {100 * np.nanmean(err):.1f} cm, max {100 * np.nanmax(err):.1f} cm, '
          f'last 2 s {100 * np.nanmean(err[tail]):.1f} cm')
    print(f'height error      mean {100 * np.nanmean(np.abs(herr)):.1f} cm')
    print(f'landmarks         {int(log[-1, 10])} at the end')
    print(f'time per frame    mean {1000 * np.mean(times):.1f} ms, p95 {1000 * np.percentile(times, 95):.1f} ms')

    if mosaic is not None and mosaic.img is not None:
        cv2.imwrite(args.mosaic, mosaic.render(trail=log[~np.isnan(log[:, 4])][:, 4:6]))
        print(f'mosaic            {args.mosaic}: {mosaic.frames} keyframes, {mosaic.describe()}')

    if args.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 5))
        a1.plot(log[:, 2], log[:, 1], 'k-', lw=1, label='truth')
        a1.plot(log[:, 5], log[:, 4], 'C1-', lw=1, label='SLAM')
        a1.plot([0], [0], 'bs', label='platform')
        a1.set_xlabel('East (m)')
        a1.set_ylabel('North (m)')
        a1.axis('equal')
        a1.legend()
        a2.plot(log[:, 0], 100 * err, label='horizontal error (cm)')
        a2.plot(log[:, 0], 100 * np.abs(herr), label='height error (cm)')
        a2.set_xlabel('time (s)')
        a2.legend()
        fig.tight_layout()
        fig.savefig(args.plot, dpi=110)
        print(f'plot              {args.plot}')


if __name__ == '__main__':
    main()
