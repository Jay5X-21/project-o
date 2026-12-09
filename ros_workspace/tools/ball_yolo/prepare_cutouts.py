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

A coloured ball is found more reliably by its colour (OpenCV HSV, hue 0-180), e.g. purple:
    python3 prepare_cutouts.py ball_photos/ cutouts/ --hsv 125,90,60 175,255,255

--backgrounds DIR also saves each photo with the ball painted out and the sky/buildings
cropped off, as real grass backgrounds for make_dataset.py --backgrounds.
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


def find_ball_by_colour(bgr, low, high):
    """(cx, cy, r) of the biggest blob in the HSV range, or None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, low, high)
    k = max(3, int(min(bgr.shape[:2]) / 300) | 1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((k * 3, k * 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((k, k), np.uint8))
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    if not contours:
        return None
    c = max(contours, key=cv2.contourArea)
    (cx, cy), r = cv2.minEnclosingCircle(c)
    # round enough to be the ball (blob area vs its circle)
    if cv2.contourArea(c) < 0.5 * np.pi * r * r or r < 5:
        return None
    return cx, cy, r


def grass_only(bgr, cx, cy, r):
    """The photo with the ball covered by real grass from next to it (no smooth blur blob
    the model could learn from) and everything above the grass cropped off."""
    out = bgr.copy()
    h, w = out.shape[:2]
    R = int(r * 1.4)
    x0, y0 = int(cx) - R, int(cy) - R
    # nearest same-sized patch beside the ball that's inside the picture
    for dx, dy in ((3 * R, 0), (-3 * R, 0), (0, 3 * R), (0, -3 * R), (3 * R, 3 * R), (-3 * R, 3 * R)):
        sx, sy = x0 + dx, y0 + dy
        if 0 <= sx and sx + 2 * R <= w and 0 <= sy and sy + 2 * R <= h:
            break
    else:
        return None
    patch = out[sy:sy + 2 * R, sx:sx + 2 * R].copy()
    feather = np.zeros((2 * R, 2 * R), np.float32)
    cv2.circle(feather, (R, R), int(R * 0.9), 1.0, -1)
    feather = cv2.GaussianBlur(feather, (0, 0), R * 0.08)[:, :, None]
    ya, yb, xa, xb = max(0, y0), min(h, y0 + 2 * R), max(0, x0), min(w, x0 + 2 * R)
    region = out[ya:yb, xa:xb].astype(np.float32)
    p_ = patch[ya - y0:yb - y0, xa - x0:xb - x0].astype(np.float32)
    f_ = feather[ya - y0:yb - y0, xa - x0:xb - x0]
    out[ya:yb, xa:xb] = (region * (1 - f_) + p_ * f_).astype(np.uint8)
    # grass: rows that are mostly green-ish (hue 25-95, some saturation)
    hsv = cv2.cvtColor(out, cv2.COLOR_BGR2HSV)
    green = cv2.inRange(hsv, (25, 40, 30), (95, 255, 255)) > 0
    rows = green.mean(axis=1)
    good = np.where(rows > 0.6)[0]
    if len(good) == 0:
        return None
    top = int(good[0] + 0.03 * h)                     # a little margin below the horizon
    out = out[top:]
    return out if out.shape[0] > 0.25 * h else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('photos')
    ap.add_argument('out')
    ap.add_argument('--size', type=int, default=256, help='saved cutout size, pixels')
    ap.add_argument('--hsv', nargs=2, metavar=('LOW', 'HIGH'),
                    help='find the ball by colour instead, e.g. 125,90,60 175,255,255 (purple)')
    ap.add_argument('--backgrounds', default='', help='also save grass-only backgrounds here')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    if args.backgrounds:
        os.makedirs(args.backgrounds, exist_ok=True)
    hsv = None
    if args.hsv:
        hsv = [tuple(int(v) for v in t.split(',')) for t in args.hsv]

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
        found = find_ball_by_colour(bgr, *hsv) if hsv else find_ball(gray)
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
        if args.backgrounds:
            bg = grass_only(bgr, cx, cy, r / 0.97)
            if bg is not None:
                cv2.imwrite(os.path.join(args.backgrounds, name + '.jpg'), bg, [cv2.IMWRITE_JPEG_QUALITY, 92])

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
