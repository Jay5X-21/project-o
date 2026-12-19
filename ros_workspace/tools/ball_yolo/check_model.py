#!/usr/bin/env python3
"""
How well does the ball detector work? Compares the YOLO model with the classic
CircleDetector on labelled images (YOLO format) and saves pictures of the results.

    python3 check_model.py ball_yolo.onnx ball_data/images/val          # synthetic val set
    python3 check_model.py ball_yolo.onnx real_frames/                   # your own frames
    python3 check_model.py ball_yolo.onnx real_frames/ --height 2.0      # also run CircleDetector

Labels are read from the matching labels/ folder if there is one (label real frames in
Roboflow or CVAT, export YOLO). Without labels it just draws what it finds.

Per detector it reports
    found      images with a ball where the right ball was found (centre within half a radius)
    missed     images with a ball where nothing was found
    false      detections where there is no ball (in empty images or in the wrong place)
    error      median distance between found and true centre, pixels
    speed      milliseconds per image
"""

import argparse
import glob
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src', 'opossum_gcs'))
from opossum_gcs import ball  # noqa: E402


def read_label(img_path, w, h):
    lab = img_path.replace(os.sep + 'images' + os.sep, os.sep + 'labels' + os.sep)
    lab = os.path.splitext(lab)[0] + '.txt'
    if not os.path.exists(lab):
        return None                                   # unknown
    rows = [r.split() for r in open(lab).read().splitlines() if r.strip()]
    if not rows:
        return []
    out = []
    for _, cx, cy, bw, bh in (map(float, r[:5]) for r in rows):
        out.append((cx * w, cy * h, max(bw * w, bh * h) / 2))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('model')
    ap.add_argument('images')
    ap.add_argument('--confidence', type=float, default=0.4)
    ap.add_argument('--height', type=float, default=None,
                    help='camera height (m) to also run CircleDetector with the right size range')
    ap.add_argument('--fx', type=float, default=376.0, help='focal length, pixels (childcalib.json)')
    ap.add_argument('--ball-diameter', type=float, default=0.22)
    ap.add_argument('--limit', type=int, default=0)
    ap.add_argument('--out', default='check_results.jpg')
    args = ap.parse_args()

    paths = sorted(p for ext in ('jpg', 'jpeg', 'png') for p in glob.glob(os.path.join(args.images, f'*.{ext}')))
    if args.limit:
        paths = paths[:args.limit]
    detectors = {'yolo': ball.YoloDetector(args.model, args.confidence)}
    if args.height:
        detectors['circle'] = ball.CircleDetector()
    r_mid = args.fx * args.ball_diameter / 2 / max(args.height or 2.0, 0.3)

    stats = {k: dict(found=0, missed=0, false=0, err=[], ms=[], with_ball=0) for k in detectors}
    tiles = []
    for path in paths:
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        h, w = gray.shape
        truth = read_label(path, w, h)
        view = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for t in truth or []:
            cv2.circle(view, (int(t[0]), int(t[1])), int(t[2]), (255, 255, 0), 1)
        for name, det in detectors.items():
            t0 = time.perf_counter()
            if name == 'circle':
                found = det.detect(gray, r_mid / 1.6, r_mid * 1.6)[:1]
            else:
                found = det.detect(gray)[:1]          # one ball: the most confident
            stats[name]['ms'].append((time.perf_counter() - t0) * 1000)
            colour = (0, 255, 0) if name == 'yolo' else (0, 128, 255)
            for b in found:
                cv2.circle(view, (int(b.u), int(b.v)), int(b.radius), colour, 2)
            if truth is None:
                continue
            s = stats[name]
            if truth:
                s['with_ball'] += 1
                tx, ty, tr = truth[0]
                if found and np.hypot(found[0].u - tx, found[0].v - ty) <= max(tr * 0.5, 4):
                    s['found'] += 1
                    s['err'].append(float(np.hypot(found[0].u - tx, found[0].v - ty)))
                elif found:
                    s['false'] += 1
                    s['missed'] += 1
                else:
                    s['missed'] += 1
            elif found:
                s['false'] += 1
        if len(tiles) < 24:
            tiles.append(cv2.resize(view, (320, 240)))

    n = len(paths)
    print(f'{n} images ({stats[next(iter(stats))]["with_ball"]} with a labelled ball)')
    for name, s in stats.items():
        wb = max(s['with_ball'], 1)
        err = f'{np.median(s["err"]):.1f} px' if s['err'] else '-'
        print(f'  {name:6s}  found {s["found"]}/{s["with_ball"]} ({100 * s["found"] / wb:.0f}%)  '
              f'missed {s["missed"]}  false {s["false"]}  error {err}  speed {np.median(s["ms"]):.0f} ms')
    if tiles:
        while len(tiles) % 4:
            tiles.append(np.zeros_like(tiles[0]))
        sheet = np.vstack([np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)])
        cv2.imwrite(args.out, sheet)
        print(f'pictures: {args.out}  (cyan = true ball, green = YOLO, orange = CircleDetector)')


if __name__ == '__main__':
    main()
