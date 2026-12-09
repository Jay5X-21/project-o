#!/usr/bin/env python3
"""
Cut the real ball out of ordinary phone photos, for make_dataset.py --cutouts.

Take ~10-20 photos of the ball from different sides (it's a sphere, so any side is a view
"from above"), on any plain-ish background, ball filling about a third of the frame or more.
This finds the ball as the biggest clean circle, cuts it out with a round mask and saves it
as a grey PNG with transparency. It also writes _check.jpg: look at it and delete any
cutout whose circle is wrong.

    python3 prepare_cutouts.py ball_photos/ cutouts/

Photos you already cropped to a square around the ball are used as they are.
"""

import argparse
import glob
import os

import cv2
import numpy as np


def find_ball(gray):
    """(cx, cy, r) of the biggest convincing circle, or None."""
    h, w = gray.shape
    if 0.9 < w / h < 1.1:
        return w / 2.0, h / 2.0, min(w, h) / 2.0 * 0.98      # already cropped to the ball
    small = 800.0 / max(h, w)
    g = cv2.resize(gray, None, fx=small, fy=small) if small < 1 else gray.copy()
    s = small if small < 1 else 1.0
    g = cv2.medianBlur(g, 5)
    side = min(g.shape)
    circles = cv2.HoughCircles(g, cv2.HOUGH_GRADIENT, dp=1.5, minDist=side / 4,
                               param1=120, param2=40, minRadius=int(side * 0.12), maxRadius=int(side * 0.55))
    if circles is None:
        return None
    cx, cy, r = max(circles[0], key=lambda c: c[2])
    return cx / s, cy / s, r / s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('photos')
    ap.add_argument('out')
    ap.add_argument('--size', type=int, default=256, help='saved cutout size, pixels')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    paths = []
    for ext in ('jpg', 'jpeg', 'png', 'JPG', 'JPEG', 'PNG'):
        paths += glob.glob(os.path.join(args.photos, f'*.{ext}'))
    checks = []
    for path in sorted(paths):
        bgr = cv2.imread(path)
        if bgr is None:
            print(f'skip (unreadable, convert HEIC to JPG first): {path}')
            continue
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        found = find_ball(gray)
        if found is None:
            print(f'no ball found: {path}  (crop it to a square around the ball and rerun)')
            continue
        cx, cy, r = found
        r *= 0.97                                   # stay just inside the edge
        x0, y0 = int(round(cx - r)), int(round(cy - r))
        side = int(round(2 * r))
        pad = cv2.copyMakeBorder(bgr, side, side, side, side, cv2.BORDER_CONSTANT)
        crop = pad[y0 + side:y0 + 2 * side, x0 + side:x0 + 2 * side]
        crop = cv2.resize(crop, (args.size, args.size), interpolation=cv2.INTER_AREA)
        alpha = np.zeros((args.size, args.size), np.uint8)
        cv2.circle(alpha, (args.size // 2, args.size // 2), args.size // 2 - 1, 255, -1, cv2.LINE_AA)
        grey = cv2.cvtColor(cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
        name = os.path.splitext(os.path.basename(path))[0]
        cv2.imwrite(os.path.join(args.out, name + '.png'), np.dstack([grey, alpha]))

        view = cv2.resize(bgr, (int(bgr.shape[1] * 240 / bgr.shape[0]), 240))
        k = 240 / bgr.shape[0]
        cv2.circle(view, (int(cx * k), int(cy * k)), int(r * k), (0, 255, 0), 2)
        checks.append(np.hstack([view, cv2.resize(grey, (240, 240))]))
        print(f'ok: {name}')

    if checks:
        width = max(c.shape[1] for c in checks)
        sheet = np.vstack([cv2.copyMakeBorder(c, 0, 4, 0, width - c.shape[1], cv2.BORDER_CONSTANT) for c in checks])
        cv2.imwrite(os.path.join(args.out, '_check.jpg'), sheet)
        print(f'{len(checks)} cutouts. Check {os.path.join(args.out, "_check.jpg")} and delete any bad ones.')


if __name__ == '__main__':
    main()
