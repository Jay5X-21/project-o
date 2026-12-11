#!/usr/bin/env python3
"""Look into a child_slam debug log (flight_log.py, written by slam_node.py) on a laptop.
No ROS needed.

    ros2 run opossum_gcs slam_replay ~/opossum_logs/drone_1/flight_2026-12-10_14-03-51
    python3 ros_workspace/src/opossum_gcs/opossum_gcs/slam_replay.py <log folder> [options]

With no options it prints what happened in the flight:
- the child's states and the SLAM's states over time;
- how often the child's /position and /attitude arrived;
- the frame rate and the time per frame on the GCS;
- tracking, the platform tags, and how far the SLAM was from the child's PX4.

--mosaic BASE   Paint the logged images, at the poses the SLAM found on the drone, into
                BASE.png, BASE_track.jpg and BASE.json (the node's format). Works on a log
                that was cut short (power lost): it uses whatever survived.
--keyframes     With --mosaic, paint only keyframes, as the node does. The default paints
                every frame with a pose, which fills in ground whose keyframe image was lost.
--align         With --mosaic, first turn and shift the SLAM's path onto PX4's positions.
                For a map that started from a wrong PX4 heading (a disturbed compass on the
                ground) and saw no tags: the SLAM keeps the heading it started with, so its map
                is turned by that error.
--video FILE    An .mp4 of the mosaic being painted, frame by frame: the map with the flight
                path and what the camera sees outlined, next to the camera image. --align,
                --keyframes and --rerun apply to it as to --mosaic. --speed sets how fast (2).
--rerun         Run the SLAM again on the logged images, with the logged priors and tags. Says
                whether it matches the drone (exactly, with the GCS's OpenCV version). --mosaic
                then uses the rerun's poses.
--set NAME=VAL  With --rerun, change a SlamParams setting (repeatable), e.g. --set n_features=1200.
--csv FILE      One row per frame.
"""

import argparse
import csv
import json
import math
import os
import sys
from collections import Counter
from dataclasses import fields

import cv2
import numpy as np

if __package__ in (None, ''):              # run as a plain script from the repo
    sys.path[0] = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
from opossum_gcs.flight_log import read_jsonl
from opossum_gcs.ground_slam import GroundSlam, SlamParams, yaw_between
from opossum_gcs.mosaic import GroundMosaic
from opossum_gcs.slam_files import MosaicWriter


def heading(R_wb):
    """Yaw of a body (or camera) rotation, radians from north toward east."""
    return math.atan2(R_wb[1, 0], R_wb[0, 0])


class Log:
    """A flight log folder, read as far as it survived."""

    def __init__(self, directory):
        self.dir = directory
        with open(os.path.join(directory, 'meta.json')) as f:
            self.meta = json.load(f)
        self.events = read_jsonl(os.path.join(directory, 'events.jsonl'))
        self.poses = read_jsonl(os.path.join(directory, 'poses.jsonl'))
        self.frames = read_jsonl(os.path.join(directory, 'frames.jsonl'))
        start = [e['t'] for e in self.events if e['kind'] == 'flight_start']
        self.t0 = start[0] if start else (self.frames[0]['t'] if self.frames else 0.0)
        self.ended = any(e['kind'] == 'log_closed' for e in self.events)
        p = self.meta['params']
        self.K = np.array(self.meta['K']) if self.meta.get('K') else None
        self.D = np.array(self.meta['D']) if self.meta.get('D') else np.zeros(5)
        self.r_body_cam = np.array(self.meta['r_body_cam'])
        self.min_height = p.get('mosaic_min_height', 0.3)
        self.resolution = p.get('mosaic_resolution', 0.005)
        self.max_px = p.get('mosaic_max_px', 4000)
        self.drone = self.meta.get('drone', p.get('drone', 'the child'))

    def image(self, record):
        """The frame's 8-bit image, or None if it wasn't saved or didn't survive. Decoded as
        the node decoded it (IMREAD_GRAYSCALE), so a rerun sees the same pixels."""
        name = record.get('image')
        if not name:
            return None
        path = os.path.join(self.dir, name)
        if not os.path.exists(path) or os.path.getsize(path) == 0:
            return None
        return cv2.imread(path, cv2.IMREAD_GRAYSCALE)

    @staticmethod
    def tags(record):
        """The platform tag points the SLAM was given with this frame: (obj, img) or None."""
        t = record.get('tags')
        if not t:
            return None
        return np.array(t['obj'], dtype=np.float64), np.array(t['img'], dtype=np.float64)

    @staticmethod
    def age(record):
        """How old the newer of the flight controller's position and attitude was, or None."""
        tel = record.get('telemetry') or {}
        ages = [a for a in (tel.get('position_age'), tel.get('attitude_age')) if a is not None]
        return max(ages) if ages else None

    def body_heading(self, R_wc):
        return heading(np.asarray(R_wc) @ self.r_body_cam.T)


# ------------------------------------------------------------------ the report

def report(log):
    m, fr = log.meta, log.frames
    say = print
    say(f'{log.dir}')
    say(f'  {m.get("created")}  on {m.get("host")}  code {m.get("git")}  '
        f'opencv {m.get("versions", {}).get("opencv")}')
    if not log.ended:
        say('  !! The log stops without an end: the GCS lost power or the node was killed. '
            'The last few seconds of what it wrote may be lost.')
    images = sum(1 for f in fr if f.get('image'))
    lost = sum(1 for f in fr if f.get('image') and log.image(f) is None) if fr else 0
    on_disk = len([n for n in os.listdir(os.path.join(log.dir, 'frames'))]) if os.path.isdir(
        os.path.join(log.dir, 'frames')) else 0
    say(f'  {len(fr)} frame records, {images} with an image file, {lost} of those unreadable; '
        f'{on_disk} image files in frames/')

    say('\nEvents')
    shown = 0
    for e in log.events:
        if e['kind'] == 'log' and e.get('level') == 'info' and 'Saved' in e.get('text', ''):
            text = e['text'].split(' (')[0]
        else:
            text = json.dumps({k: v for k, v in e.items() if k not in ('t', 'wall', 'kind')})
        if shown < 80:
            say(f'  {e["t"] - log.t0:7.1f} s  {e["kind"]:13s} {text[:120]}')
        shown += 1
    if shown > 80:
        say(f'  ... {shown - 80} more in events.jsonl')

    timeout = m['params'].get('prior_timeout', 0.5)
    for kind, topic, expect in (('position', 'position', 50), ('attitude', 'attitude', 10)):
        tp = np.array([p['t'] for p in log.poses if p.get('kind') == kind])
        if len(tp) < 2:
            say(f'\n/{log.drone}/{topic}: {"none" if not len(tp) else "one"} logged')
            continue
        span = tp[-1] - tp[0]
        rate = (len(tp) - 1) / span if span > 0 else 0.0
        gaps = np.diff(tp)
        say(f'\n/{log.drone}/{topic}: {len(tp)} in {span:.0f} s = {rate:.1f} per second '
            f'(the firmware sends {expect}); longest gap {gaps.max():.2f} s')
        long_gaps = int(np.sum(gaps > timeout))
        if long_gaps:
            say(f'  !! {long_gaps} gaps longer than prior_timeout ({timeout} s): the SLAM had no prior '
                'then. The micro-ROS link to the child dropped out or was too busy.')

    if not fr:
        return
    t = np.array([f['t'] for f in fr]) - log.t0
    stamp = np.array([f['stamp'] for f in fr])
    ms = np.array([f['proc_ms'] for f in fr])
    dt = np.diff(stamp)
    say(f'\nFrames: {len(fr)} over {stamp[-1] - stamp[0]:.0f} s = '
        f'{(len(fr) - 1) / max(stamp[-1] - stamp[0], 1e-9):.1f} per second')
    if len(dt):
        step = float(np.median(dt))
        skipped = int(np.sum(np.maximum(np.round(dt / step) - 1, 0)))
        say(f'  camera time between processed frames: median {1000 * step:.0f} ms, max {1000 * dt.max():.0f} ms '
            f'({skipped} gaps of a frame or more beyond that)')
    say(f'  SLAM time per frame on the GCS: median {np.median(ms):.0f} ms, 95% {np.percentile(ms, 95):.0f} ms, '
        f'max {ms.max():.0f} ms')
    prior = np.array([f['prior'] is not None for f in fr])
    say(f'  flight controller prior available for {100 * prior.mean():.0f}% of frames')
    seen = sum(1 for f in fr if f.get('tags'))
    used = sum(1 for f in fr if f.get('tags_used'))
    say(f'  platform tags seen in {seen} frames, used to set the pose in {used}')
    if seen:
        ids = Counter(i for f in fr if f.get('tags') for i in f['tags'].get('ids', []))
        say('  tags by id: ' + ', '.join(f'{i}: {n}' for i, n in sorted(ids.items())))
    if any('forwarded' in f for f in fr):
        say(f'  poses forwarded to PX4: {sum(1 for f in fr if f.get("forwarded"))}')

    states = Counter(f['state'] for f in fr)
    ok = np.array([f['ok'] for f in fr])
    say(f'\nSLAM: ' + ', '.join(f'{k} {v}' for k, v in states.items()) +
        f'; restarts {max(f["resets"] for f in fr)}; loop closures '
        f'{sum(1 for e in log.events if e["kind"] == "loop_closed")}')
    if ok.any():
        inl = np.array([f['inliers'] for f in fr])[ok]
        say(f'  features per frame median {np.median([f["features"] for f in fr]):.0f}; '
            f'inliers while tracking median {np.median(inl):.0f}, lowest {inl.min()}')
    spans, start = [], None
    first = next((i for i, f in enumerate(fr) if f['state'] == 'tracking'), None)
    for i in range(first or 0, len(fr) if first is not None else 0):
        if fr[i]['state'] != 'tracking' and start is None:
            start = i
        elif fr[i]['state'] == 'tracking' and start is not None:
            spans.append((start, i))
            start = None
    if start is not None:
        spans.append((start, len(fr) - 1))
    for a, b in sorted(spans, key=lambda s: stamp[s[0]] - stamp[s[1]])[:5]:
        say(f'  lost at {t[a]:.1f} s for {stamp[b] - stamp[a]:.1f} s')

    # SLAM against PX4, where both exist. The prior is the child's /position and /attitude seen
    # through the camera mount, up to prior_timeout old.
    pairs = [f for f in fr if f['ok'] and f['prior'] is not None]
    if pairs:
        horiz = np.array([math.hypot(f['c'][0] - f['prior']['c'][0], f['c'][1] - f['prior']['c'][1]) for f in pairs])
        height = np.array([f['prior']['c'][2] - f['c'][2] for f in pairs])
        yaw = np.degrees([yaw_between(np.array(f['R_wc']), np.array(f['prior']['R_wc'])) for f in pairs])
        say(f'\nSLAM vs PX4 ({len(pairs)} frames with both):')
        say(f'  horizontal: median {100 * np.median(horiz):.0f} cm, 95% {100 * np.percentile(horiz, 95):.0f} cm, '
            f'max {100 * horiz.max():.0f} cm')
        say(f'  height (SLAM minus PX4): median {100 * np.median(height):+.0f} cm')
        say(f'  heading (SLAM minus PX4): median {np.median(yaw):+.0f} deg, from {yaw.min():+.0f} to {yaw.max():+.0f}')
        if abs(np.median(yaw)) > 20:
            say('  !! The headings disagree. Either the map started from a wrong (old) PX4 heading, '
                'or PX4\'s heading is wrong (compass), or camera_yaw_deg is wrong (then it is the same '
                'every flight). Once the SLAM uses the tags, its heading is the platform\'s.')


# ------------------------------------------------------------------ rerunning the SLAM

def slam_params(log, overrides):
    known = {f.name: f for f in fields(SlamParams)}
    saved = {k: v for k, v in log.meta.get('slam_params', {}).items() if k in known}
    p = SlamParams(**saved)
    for item in overrides:
        name, _, value = item.partition('=')
        if name not in known:
            raise SystemExit(f'--set {name}: not a SlamParams setting')
        kind = type(getattr(p, name))
        setattr(p, name, kind(float(value)) if kind in (int, float) else kind(value))
    return p


def rerun(log, overrides):
    """The SLAM again over the logged images. Returns {frame index: result}."""
    if log.K is None:
        raise SystemExit('meta.json has no camera intrinsics: cannot rerun')
    slam = GroundSlam(log.K, log.D, slam_params(log, overrides))
    out, same, differ, worst, skipped = {}, 0, 0, 0.0, 0
    for f in log.frames:
        gray = log.image(f)
        if gray is None:
            skipped += 1
            continue
        prior = None
        if f['prior'] is not None:
            prior = (np.array(f['prior']['R_wc']), np.array(f['prior']['c']))
        r = slam.process(gray, f['stamp'], prior=prior, tags=log.tags(f))
        out[f['i']] = r
        if r.state == f['state'] and r.ok == f['ok'] and (
                not r.ok or np.allclose(r.c, f['c'], atol=1e-6)):
            same += 1
        else:
            differ += 1
            if r.ok and f['ok']:
                worst = max(worst, float(np.linalg.norm(np.asarray(r.c) - np.array(f['c']))))
    print(f'\nRerun: {len(out)} frames, {same} the same as on the drone, {differ} different '
          f'(largest position difference {100 * worst:.0f} cm)')
    if skipped:
        print(f'  {skipped} frames had no image and were skipped: from the first of those on, '
              'the rerun cannot match the drone.')
    here_cv = cv2.__version__
    there_cv = log.meta.get('versions', {}).get('opencv')
    if differ and not overrides and here_cv != there_cv:
        print(f'  OpenCV here is {here_cv}, on the GCS {there_cv}: ORB differs a little between '
              'versions, so small differences are expected.')
    ok = [r for r in out.values() if r.ok]
    print(f'  tracking {len(ok)} of {len(out)} frames, restarts {slam.resets}, map {len(slam.pts)} landmarks')
    return out


# ------------------------------------------------------------------ mosaic and CSV

def poses(log, results=None):
    """(record, R_wc, c, keyframe) for every frame with a pose, from the drone or the rerun."""
    for f in log.frames:
        if results is not None:
            r = results.get(f['i'])
            if r is not None and r.ok:
                yield f, r.R_wc, r.c, r.keyframe
        elif f['ok']:
            yield f, np.array(f['R_wc']), np.array(f['c']), f['keyframe']


def px4_fit(log, results=None):
    """Turn about the vertical and shift that best put the SLAM's path on PX4's positions."""
    pairs = [(c[:2], f['prior']['c'][:2]) for f, _, c, _ in poses(log, results) if f['prior'] is not None]
    if len(pairs) < 10:
        raise SystemExit(f'--align: only {len(pairs)} frames have both a SLAM pose and a PX4 pose')
    a = np.array([p[0] for p in pairs], float)
    b = np.array([p[1] for p in pairs], float)
    am, bm = a.mean(axis=0), b.mean(axis=0)
    a0, b0 = a - am, b - bm
    th = math.atan2(np.sum(a0[:, 0] * b0[:, 1] - a0[:, 1] * b0[:, 0]), np.sum(a0 * b0))
    R2 = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    t = bm - R2 @ am
    before = np.linalg.norm(a - b, axis=1)
    after = np.linalg.norm(a @ R2.T + t - b, axis=1)
    print(f'  aligned to PX4 over {len(pairs)} frames: turned {math.degrees(th):+.0f} deg, shifted '
          f'N {t[0]:+.2f} m, E {t[1]:+.2f} m. SLAM to PX4 distance: median {100 * np.median(before):.0f} cm '
          f'before, {100 * np.median(after):.0f} cm after (max {100 * after.max():.0f} cm)')
    R3 = np.eye(3)
    R3[:2, :2] = R2
    return R3, np.array([t[0], t[1], 0.0]), math.degrees(th)


def track(log, results=None, align=False):
    """Every logged frame in order, with its pose (R_wc, c, keyframe) or None; turned onto
    PX4's positions if align. Also returns the turn in degrees."""
    R_fix, t_fix, turned = px4_fit(log, results) if align else (np.eye(3), np.zeros(3), 0.0)
    with_pose = {f['i']: (R_wc, c, kf) for f, R_wc, c, kf in poses(log, results)}
    out = []
    for f in log.frames:
        pose = with_pose.get(f['i'])
        if pose is not None:
            pose = (R_fix @ pose[0], R_fix @ pose[1] + t_fix, pose[2])
        out.append((f, pose))
    return out, turned


def footprint(K_inv, R_wc, c, w, h, max_range):
    """Ground (north, east) under the image corners, as GroundMosaic.add bounds them."""
    height = -float(c[2])
    corners = np.array([[0, 0, 1], [w, 0, 1], [w, h, 1], [0, h, 1]], float)
    rays = (R_wc @ (K_inv @ corners.T)).T
    out = []
    for ray in rays:
        if ray[2] > 1e-6:
            out.append(c[:2] + height / ray[2] * ray[:2])
        else:
            out.append(c[:2] + 1e6 * ray[:2] / max(np.linalg.norm(ray[:2]), 1e-9))
    reach = max_range * height
    return np.clip(np.array(out), c[:2] - reach, c[:2] + reach)


def mosaic(log, base, results=None, keyframes=False, align=False):
    if log.K is None:
        raise SystemExit('meta.json has no camera intrinsics: cannot paint')
    frames, turned = track(log, results, align)
    mos = GroundMosaic(log.K, log.D, log.resolution, log.max_px)
    trail, here, painted, missing = [], None, 0, 0
    for f, pose in frames:
        if pose is None:
            continue
        R_wc, c, kf = pose
        trail.append((float(c[0]), float(c[1])))
        here = (float(c[0]), float(c[1]), log.body_heading(R_wc))
        if -c[2] < log.min_height or (keyframes and not kf):
            continue
        gray = log.image(f)
        if gray is None:
            missing += 1
            continue
        painted += mos.add(gray, R_wc, c)
    if not painted:
        raise SystemExit('Nothing to paint: no frame with both an image and a pose above mosaic_min_height')
    path = np.array(trail)
    mos._fit(path[:, 0].min() - 0.5, path[:, 0].max() + 0.5, path[:, 1].min() - 0.5, path[:, 1].max() + 0.5)
    meta = {
        'reconstructed_from': os.path.abspath(log.dir),
        'poses': 'SLAM rerun on this computer' if results is not None else 'SLAM on the drone, as logged',
        'aligned_to_px4_turn_deg': round(turned, 1) if align else None,
        'frames_painted': painted,
        'frames_with_pose_but_no_image': missing,
        'frame': f'local frame of {log.drone} (its /position): north and east in metres',
    }
    MosaicWriter(log=lambda level, text: print(f'  {text}')).save(base, mos, trail, here, meta, background=False)
    print(f'  {painted} frames painted; {missing} more had a pose but no image. The path drawn on '
          f'{os.path.basename(base)}_track.jpg is every pose, including those.')


def video(log, path, results=None, keyframes=False, align=False, speed=2.0):
    if log.K is None:
        raise SystemExit('meta.json has no camera intrinsics: cannot paint')
    frames, turned = track(log, results, align)
    w, h = log.meta.get('image_size') or (640, 480)
    mos = GroundMosaic(log.K, log.D, log.resolution, log.max_px)
    K_inv = np.linalg.inv(log.K)

    # The whole flight's ground, to fix the view (and the mosaic canvas) from the start.
    pts = [pose[1][:2] for _, pose in frames if pose is not None]
    pts += [p for _, pose in frames if pose is not None and -pose[1][2] >= log.min_height
            for p in footprint(K_inv, pose[0], pose[1], w, h, mos.max_range)]
    if not pts:
        raise SystemExit('No poses in this log: nothing to show')
    pts = np.array(pts)
    (n_lo, e_lo), (n_hi, e_hi) = pts.min(axis=0) - 0.5, pts.max(axis=0) + 0.5
    mos._fit(n_lo, n_hi, e_lo, e_hi)
    S, W = 1080, 1920                              # map panel side, video width
    s = (S - 40) / max(n_hi - n_lo, e_hi - e_lo)  # video pixels per metre
    ox, oy = (S - (e_hi - e_lo) * s) / 2, (S - (n_hi - n_lo) * s) / 2

    def px(n, e):
        return int(round(ox + (e - e_lo) * s)), int(round(oy + (n_hi - n) * s))

    def map_panel():
        k = mos.res * s
        rows, cols = mos.img.shape
        small = cv2.resize(mos.img, (max(1, round(cols * k)), max(1, round(rows * k))), interpolation=cv2.INTER_AREA)
        panel = np.zeros((S, S), np.uint8)
        x0, y0 = px(mos.n0, mos.e0)
        xa, ya = max(x0, 0), max(y0, 0)
        xb, yb = min(x0 + small.shape[1], S), min(y0 + small.shape[0], S)
        if xb > xa and yb > ya:
            panel[ya:yb, xa:xb] = small[ya - y0:yb - y0, xa - x0:xb - x0]
        out = cv2.cvtColor(panel, cv2.COLOR_GRAY2BGR)
        bar = next(m for m in (20, 10, 5, 2, 1, 0.5) if m * s <= 220)       # scale bar
        cv2.line(out, (20, S - 25), (20 + int(bar * s), S - 25), (255, 255, 255), 3)
        cv2.putText(out, f'{bar:g} m', (20, S - 35), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.arrowedLine(out, (40, 80), (40, 30), (255, 255, 255), 2, cv2.LINE_AA, tipLength=0.3)
        cv2.putText(out, 'N', (55, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        return out

    stamps = np.array([f['stamp'] for f, _ in frames])
    rate = (len(stamps) - 1) / max(stamps[-1] - stamps[0], 1e-9)
    fps = float(min(max(speed * rate, 1.0), 60.0))
    writer = None
    for codec in ('avc1', 'mp4v'):
        writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*codec), fps, (W, S))
        if writer.isOpened():
            break
    if writer is None or not writer.isOpened():
        raise SystemExit(f'Cannot write {path}: no mp4 encoder in this OpenCV')

    name = os.path.basename(os.path.normpath(log.dir)).replace('flight_', 'Flight ')
    base_map, trail, painted, frame = map_panel(), [], 0, None
    for f, pose in frames:
        gray = log.image(f)
        if pose is not None:
            R_wc, c, kf = pose
            trail.append(px(c[0], c[1]))
            if gray is not None and -c[2] >= log.min_height and (kf or not keyframes):
                if mos.add(gray, R_wc, c):
                    painted += 1
                    base_map = map_panel()
        frame = np.zeros((S, W, 3), np.uint8)
        frame[:, :S] = base_map
        if len(trail) > 1:
            cv2.polylines(frame, [np.array(trail, np.int32)], False, (255, 200, 0), 2, cv2.LINE_AA)
        if pose is not None:
            box = np.array([px(n, e) for n, e in footprint(K_inv, R_wc, c, w, h, mos.max_range)], np.int32)
            cv2.polylines(frame, [box], True, (0, 200, 255), 2, cv2.LINE_AA)
            yaw = log.body_heading(R_wc)
            tip = px(c[0] + 0.6 * math.cos(yaw), c[1] + 0.6 * math.sin(yaw))
            cv2.line(frame, trail[-1], tip, (0, 0, 255), 3, cv2.LINE_AA)
            cv2.circle(frame, trail[-1], 7, (0, 0, 255), -1, cv2.LINE_AA)

        x, top = S + 40, 40                         # right: the camera, and the numbers
        cam_w = W - S - 80
        cam_h = int(cam_w * h / w)
        if gray is not None:
            frame[top:top + cam_h, x:x + cam_w] = cv2.cvtColor(
                cv2.resize(gray, (cam_w, cam_h), interpolation=cv2.INTER_AREA), cv2.COLOR_GRAY2BGR)
        else:
            cv2.rectangle(frame, (x, top), (x + cam_w, top + cam_h), (80, 80, 80), 1)
            for j, line in enumerate(['camera image not saved', '(lost when the GCS lost power)'
                                      if not log.ended else '(not logged)']):
                cv2.putText(frame, line, (x + 30, top + cam_h // 2 + 40 * j), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                            (160, 160, 160), 2, cv2.LINE_AA)
        lines = [name, f'{f["t"] - log.t0:5.1f} s    ({speed:g}x speed)',
                 f'SLAM {f["state"]}' + (f', {f["inliers"]} features matched' if pose is not None else '')
                 + (', tags' if f.get('tags_used') else ''),
                 f'height {-c[2]:.1f} m' if pose is not None else '',
                 f'{painted} frames painted into the map']
        if align:
            lines.append(f'map turned {turned:+.0f} deg onto PX4\'s path')
        for j, line in enumerate(lines):
            cv2.putText(frame, line, (x, top + cam_h + 60 + 48 * j), cv2.FONT_HERSHEY_SIMPLEX,
                        1.0 if j else 1.2, (255, 255, 255), 2, cv2.LINE_AA)
        writer.write(frame)
    for _ in range(int(3 * fps)):                   # hold the finished map for 3 s
        writer.write(frame)
    writer.release()
    print(f'  wrote {path}: {len(frames)} frames at {fps:.0f} fps ({len(frames) / fps + 3:.0f} s), '
          f'{painted} painted')


def write_csv(log, path, results=None):
    cols = ['i', 't_s', 'stamp', 'image', 'state', 'ok', 'north', 'east', 'height', 'heading_deg',
            'inliers', 'matches', 'landmarks', 'features', 'keyframe', 'loop_closed', 'resets', 'proc_ms',
            'tags_seen', 'tag_ids', 'tags_used', 'forwarded',
            'px4_north', 'px4_east', 'px4_height', 'px4_heading_deg', 'telemetry_age_s']
    if results is not None:
        cols += ['rerun_state', 'rerun_north', 'rerun_east', 'rerun_height']
    with open(path, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for f in log.frames:
            c, pr = f['c'], f['prior']
            row = [f['i'], round(f['t'] - log.t0, 3), f['stamp'], bool(f.get('image')), f['state'], f['ok'],
                   *(c[:2] if c else ['', '']), -c[2] if c else '',
                   round(math.degrees(log.body_heading(f['R_wc'])), 1) if c else '',
                   f['inliers'], f['matches'], f['landmarks'], f['features'], f['keyframe'], f['loop_closed'],
                   f['resets'], f['proc_ms'],
                   bool(f.get('tags')), ' '.join(str(i) for i in (f.get('tags') or {}).get('ids', [])),
                   bool(f.get('tags_used')), bool(f.get('forwarded')),
                   *(pr['c'][:2] if pr else ['', '']), -pr['c'][2] if pr else '',
                   round(math.degrees(log.body_heading(pr['R_wc'])), 1) if pr else '',
                   log.age(f) if log.age(f) is not None else '']
            if results is not None:
                r = results.get(f['i'])
                row += [r.state, *r.c[:2], -r.c[2]] if r is not None and r.ok else [
                    r.state if r is not None else '', '', '', '']
            w.writerow(row)
    print(f'  wrote {path}')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument('log', help='a flight_<time> folder from ~/opossum_logs/<drone>')
    ap.add_argument('--mosaic', metavar='BASE', help='write BASE.png, BASE_track.jpg, BASE.json')
    ap.add_argument('--keyframes', action='store_true', help='paint only keyframes')
    ap.add_argument('--align', action='store_true', help="turn and shift the map onto PX4's positions")
    ap.add_argument('--rerun', action='store_true', help='run the SLAM again on the logged images')
    ap.add_argument('--set', action='append', default=[], metavar='NAME=VALUE', help='SlamParams change for --rerun')
    ap.add_argument('--csv', metavar='FILE', help='one row per frame')
    ap.add_argument('--video', metavar='FILE', help='.mp4 of the mosaic being painted')
    ap.add_argument('--speed', type=float, default=2.0, help='video speed (default 2x)')
    a = ap.parse_args(argv)
    if a.set and not a.rerun:
        ap.error('--set needs --rerun')
    if (a.align or a.keyframes) and not (a.mosaic or a.video):
        ap.error('--align and --keyframes go with --mosaic or --video')

    log = Log(a.log)
    report(log)
    results = rerun(log, a.set) if a.rerun else None
    if a.mosaic:
        print('\nMosaic')
        mosaic(log, os.path.expanduser(a.mosaic), results, a.keyframes, a.align)
    if a.video:
        print('\nVideo')
        video(log, os.path.expanduser(a.video), results, a.keyframes, a.align, a.speed)
    if a.csv:
        write_csv(log, os.path.expanduser(a.csv), results)


if __name__ == '__main__':
    main()
