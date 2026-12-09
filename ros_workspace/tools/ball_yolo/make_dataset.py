#!/usr/bin/env python3
"""
Build a synthetic YOLO dataset of the ball seen from the child's downward greyscale camera.

Each image is grass (real photos from --backgrounds, otherwise procedural) with at most one
ball, sized exactly as the child's camera would see it from a random height (uses the
real calibration, childcalib.json), plus the things a park throws at a camera: the ball's
shadow, tree and drone shadows, white flowers, leaves, plain round look-alikes (frisbees,
lids), blur, sensor noise, vignetting and JPEG compression from the video stream.

    python3 make_dataset.py --out ball_data                         # drawn soccer ball, procedural grass
    python3 make_dataset.py --out ball_data --backgrounds grass_photos/ --cutouts cutouts/

--cutouts: real ball photos prepared by prepare_cutouts.py (mixed with the drawn ball).
--ball plain: train for a one-colour ball instead of a soccer ball.

Our purple ball (plain light grey in the grey camera), from photos taken in the park:
    python3 prepare_cutouts.py park_photos/ cutouts/ --hsv 125,90,60 175,255,255 --backgrounds grass/
    python3 make_dataset.py --out purple_data --ball plain --plain-grey-range 0.45 0.75 \
        --cutouts cutouts/ --cutout-fraction 0.8 --backgrounds grass/ --no-lookalikes

Output (YOLO format, single class 'ball'):
    <out>/images/{train,val}/*.jpg  <out>/labels/{train,val}/*.txt  <out>/data.yaml
"""

import argparse
import json
import math
import os

import cv2
import numpy as np

import sprites

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CALIB = os.path.join(HERE, '..', '..', 'src', 'opossum_gcs', 'config', 'childcalib.json')


def load_camera(path):
    with open(path) as f:
        c = json.load(f)
    K = np.array(c['K'], dtype=float).reshape(3, 3)
    D = np.array(c['dist'], dtype=float).reshape(-1)
    w, h = c.get('image_size', [640, 480])
    return K, D, int(w), int(h)


def ball_radius_px(K, D, u, v, height, ball_radius):
    """Apparent radius of the ball centred at pixel (u, v) with the camera `height` above the
    ground: same maths as ball.expected_radius_px, along the real (undistorted) ray."""
    p = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), K, D).reshape(2)
    cos_t = 1.0 / math.sqrt(1.0 + p[0] ** 2 + p[1] ** 2)       # angle off straight down
    distance = (height - ball_radius) / cos_t
    return float(K[0, 0]) * ball_radius / max(distance, 1e-6)


def paste(img, sprite, alpha, cx, cy):
    """Alpha-blend sprite centred at (cx, cy); clips at the image edge."""
    s = sprite.shape[0]
    x0, y0 = int(round(cx - s / 2)), int(round(cy - s / 2))
    h, w = img.shape
    xa, ya, xb, yb = max(0, x0), max(0, y0), min(w, x0 + s), min(h, y0 + s)
    if xa >= xb or ya >= yb:
        return
    sp = sprite[ya - y0:yb - y0, xa - x0:xb - x0]
    al = alpha[ya - y0:yb - y0, xa - x0:xb - x0]
    img[ya:yb, xa:xb] = img[ya:yb, xa:xb] * (1 - al) + sp * al


def soft_blob(h, w, cx, cy, ax, ay, angle, blur):
    m = np.zeros((h, w), np.float32)
    cv2.ellipse(m, (int(cx), int(cy)), (max(1, int(ax)), max(1, int(ay))), angle, 0, 360, 1.0, -1)
    return cv2.GaussianBlur(m, (0, 0), max(0.5, blur))


def add_distractors(img, rng, r_ball, lookalikes=True):
    """Park clutter. Plain round discs about ball size teach the model that the pattern
    matters, not just 'something round and bright'."""
    h, w = img.shape
    for _ in range(rng.integers(0, 4)):                            # white flowers / paper bits
        r = rng.uniform(1.5, 6)
        cv2.circle(img, (int(rng.integers(0, w)), int(rng.integers(0, h))), int(r),
                   float(rng.uniform(0.75, 1.0)), -1, cv2.LINE_AA)
    for _ in range(rng.integers(0, 5)):                            # leaves / twigs
        x, y = rng.integers(0, w), rng.integers(0, h)
        if rng.random() < 0.5:
            cv2.ellipse(img, (int(x), int(y)), (int(rng.uniform(3, 12)), int(rng.uniform(2, 6))),
                        rng.uniform(0, 180), 0, 360, float(rng.uniform(0.05, 0.45)), -1, cv2.LINE_AA)
        else:
            a, L = rng.uniform(0, math.pi), rng.uniform(10, 50)
            cv2.line(img, (int(x), int(y)), (int(x + L * math.cos(a)), int(y + L * math.sin(a))),
                     float(rng.uniform(0.1, 0.5)), int(rng.integers(1, 3)), cv2.LINE_AA)
    if lookalikes and rng.random() < 0.2:                          # round look-alike
        r = r_ball * rng.uniform(0.6, 1.5)
        tone = rng.choice([rng.uniform(0.75, 0.95), rng.uniform(0.05, 0.25)])
        disc, a, _ = sprites.plain_ball(max(8, int(2 * r)), rng, grey=tone)
        flat = rng.random() < 0.5                                  # frisbee / lid: flat, no shading
        if flat:
            disc = np.where(a > 0, tone, 0).astype(np.float32)
        paste(img, disc, a, rng.uniform(0, w), rng.uniform(0, h))


def camera_effects(img, rng):
    h, w = img.shape
    # exposure / contrast / gamma
    img = np.clip((img - 0.5) * rng.uniform(0.7, 1.3) + 0.5 + rng.uniform(-0.15, 0.15), 0, 1)
    img = np.power(img, rng.uniform(0.7, 1.4))
    # vignetting
    if rng.random() < 0.6:
        y, x = np.mgrid[0:h, 0:w]
        r2 = ((x - w / 2) / (w / 2)) ** 2 + ((y - h / 2) / (h / 2)) ** 2
        img = img * (1 - rng.uniform(0.0, 0.35) * r2 / 2)
    # blur: focus and motion
    if rng.random() < 0.5:
        img = cv2.GaussianBlur(img, (0, 0), rng.uniform(0.4, 1.6))
    if rng.random() < 0.3:
        k = int(rng.integers(3, 9))
        kernel = np.zeros((k, k), np.float32)
        kernel[k // 2, :] = 1.0 / k
        M = cv2.getRotationMatrix2D((k / 2 - 0.5, k / 2 - 0.5), rng.uniform(0, 180), 1)
        kernel = cv2.warpAffine(kernel, M, (k, k))
        img = cv2.filter2D(img, -1, kernel / max(kernel.sum(), 1e-6))
    # sensor noise
    img = img + rng.normal(0, rng.uniform(0.0, 0.04), img.shape).astype(np.float32)
    out = (np.clip(img, 0, 1) * 255).astype(np.uint8)
    # video stream compression
    q = int(rng.integers(25, 92))
    out = cv2.imdecode(cv2.imencode('.jpg', out, [cv2.IMWRITE_JPEG_QUALITY, q])[1], cv2.IMREAD_GRAYSCALE)
    return out


def make_image(rng, K, D, w, h, args, backgrounds, cutouts):
    img = sprites.photo_background(backgrounds, h, w, rng) if backgrounds else sprites.grass(h, w, rng)

    # tree / building shade over part of the field
    if rng.random() < 0.35:
        shade = soft_blob(h, w, rng.uniform(0, w), rng.uniform(0, h), rng.uniform(80, 400),
                          rng.uniform(60, 300), rng.uniform(0, 180), rng.uniform(15, 50))
        img = img * (1 - shade * rng.uniform(0.3, 0.65))

    height = rng.uniform(args.min_height, args.max_height)
    r_center = ball_radius_px(K, D, w / 2, h / 2, height, args.ball_diameter / 2)
    label = None

    if rng.random() >= args.empty_fraction:
        # anywhere in the frame, including partly off the edge
        cx = rng.uniform(-0.3 * r_center, w + 0.3 * r_center)
        cy = rng.uniform(-0.3 * r_center, h + 0.3 * r_center)
        r = ball_radius_px(K, D, min(max(cx, 0), w - 1), min(max(cy, 0), h - 1), height, args.ball_diameter / 2)
        r *= rng.uniform(0.93, 1.07)                               # height / calibration error
        size = max(6, int(round(2 * r)))
        if cutouts and rng.random() < args.cutout_fraction:
            ball, alpha, sun = sprites.cutout_ball(cutouts, size, rng)
        elif args.ball == 'plain':
            grey = args.plain_grey
            if grey is None and args.plain_grey_range:
                grey = rng.uniform(*args.plain_grey_range)
            ball, alpha, sun = sprites.plain_ball(size, rng, grey=grey)
        else:
            ball, alpha, sun = sprites.soccer_ball(size, rng)

        # the ball's own shadow, away from the sun
        horiz = np.hypot(sun[0], sun[1])
        if horiz > 0.05:
            stretch = 1.0 + min(2.5, horiz / max(sun[2], 0.2))
            off = r * stretch * 0.6
            sx = cx + off * sun[0] / horiz
            sy = cy + off * sun[1] / horiz          # picture y is down, sun y is up
            shadow = soft_blob(h, w, sx, sy, r * stretch, r * 0.95, math.degrees(math.atan2(sun[1], sun[0])), r * 0.25)
            img = img * (1 - shadow * rng.uniform(0.25, 0.55))
        paste(img, ball, alpha, cx, cy)

        x1, y1, x2, y2 = cx - r, cy - r, cx + r, cy + r
        vx1, vy1, vx2, vy2 = max(0, x1), max(0, y1), min(w, x2), min(h, y2)
        visible = max(0, vx2 - vx1) * max(0, vy2 - vy1) / ((x2 - x1) * (y2 - y1))
        if visible >= 0.4:
            label = ((vx1 + vx2) / 2 / w, (vy1 + vy2) / 2 / h, (vx2 - vx1) / w, (vy2 - vy1) / h)
        else:
            label = 'skip'                         # a sliver of ball: neither positive nor negative

    # the drone's own shadow sometimes
    if rng.random() < 0.15:
        d = soft_blob(h, w, rng.uniform(0, w), rng.uniform(0, h), rng.uniform(20, 70),
                      rng.uniform(20, 70), 0, rng.uniform(4, 15))
        img = img * (1 - d * rng.uniform(0.3, 0.6))

    add_distractors(img, rng, r_center, lookalikes=not args.no_lookalikes)
    return camera_effects(img, rng), label


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--n-train', type=int, default=4000)
    ap.add_argument('--n-val', type=int, default=500)
    ap.add_argument('--calibration', default=DEFAULT_CALIB)
    ap.add_argument('--ball', choices=['soccer', 'plain'], default='soccer')
    ap.add_argument('--plain-grey', type=float, default=None, help='0-1 grey of a plain ball (random if unset)')
    ap.add_argument('--plain-grey-range', type=float, nargs=2, default=None, metavar=('LOW', 'HIGH'),
                    help='random grey of the drawn plain ball, e.g. 0.45 0.75')
    ap.add_argument('--no-lookalikes', action='store_true',
                    help="no plain round decoys: use for a ball that is plain in grey (they'd be wrong 'not ball' examples)")
    ap.add_argument('--ball-diameter', type=float, default=0.22, help='metres (size 5 soccer ball: 0.22)')
    ap.add_argument('--min-height', type=float, default=0.8, help='camera height above ground, metres')
    ap.add_argument('--max-height', type=float, default=3.5)
    ap.add_argument('--empty-fraction', type=float, default=0.2, help='images with no ball')
    ap.add_argument('--backgrounds', default='', help='folder of real grass photos (top-down)')
    ap.add_argument('--cutouts', default='', help='folder from prepare_cutouts.py')
    ap.add_argument('--cutout-fraction', type=float, default=0.5, help='share of balls from real photos')
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()

    K, D, w, h = load_camera(args.calibration)
    backgrounds = sprites.load_backgrounds(args.backgrounds) if args.backgrounds else []
    cutouts = sprites.load_cutouts(args.cutouts) if args.cutouts else []
    print(f'camera {w}x{h} fx={K[0, 0]:.0f} | backgrounds: {len(backgrounds) or "procedural"} | '
          f'real ball cutouts: {len(cutouts)}')
    for height in (args.min_height, 2.0, args.max_height):
        r = ball_radius_px(K, D, w / 2, h / 2, height, args.ball_diameter / 2)
        print(f'  ball from {height:.1f} m straight below: {2 * r:.0f} px across')

    rng = np.random.default_rng(args.seed)
    for split, n in (('train', args.n_train), ('val', args.n_val)):
        os.makedirs(os.path.join(args.out, 'images', split), exist_ok=True)
        os.makedirs(os.path.join(args.out, 'labels', split), exist_ok=True)
        made = 0
        while made < n:
            img, label = make_image(rng, K, D, w, h, args, backgrounds, cutouts)
            if label == 'skip':
                continue
            name = f'{split}_{made:05d}'
            cv2.imwrite(os.path.join(args.out, 'images', split, name + '.jpg'), img,
                        [cv2.IMWRITE_JPEG_QUALITY, 95])
            with open(os.path.join(args.out, 'labels', split, name + '.txt'), 'w') as f:
                if label:
                    f.write('0 %.6f %.6f %.6f %.6f\n' % label)
            made += 1
            if made % 500 == 0:
                print(f'  {split}: {made}/{n}')

    with open(os.path.join(args.out, 'data.yaml'), 'w') as f:
        f.write(f'path: {os.path.abspath(args.out)}\ntrain: images/train\nval: images/val\nnames:\n  0: ball\n')
    print(f'done: {os.path.join(args.out, "data.yaml")}')


if __name__ == '__main__':
    main()
