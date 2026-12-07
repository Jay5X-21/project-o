"""Top-down image of the ground stitched from SLAM keyframes (plain OpenCV, no ROS).

The SLAM takes the ground to be flat (z = 0), so a frame with a known pose maps
onto it by a homography: undistort, then warp into a north-up canvas at a fixed
metres per pixel. Each ground pixel keeps the view in which it was nearest the
image centre (least lens distortion, least perspective stretch).

The paint is not moved when a loop closes or the map restarts: frames painted
from a drifted pose stay where they were painted.

Canvas: row 0 is the north edge, column 0 the west edge; it grows as the drone
flies, up to max_px a side.
"""

import math

import cv2
import numpy as np


class GroundMosaic:

    def __init__(self, K, D, resolution=0.005, max_px=4000, max_range=3.0, grow=1.0):
        """
        resolution  metres per mosaic pixel
        max_px      largest canvas side, pixels; ground beyond it is dropped
        max_range   paint at most this many camera heights from the point below it
        grow        when the canvas grows, add at least this many metres
        """
        self.K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        self.D = np.asarray(D, dtype=np.float64).reshape(-1)
        self.res = float(resolution)
        self.max_px = int(max_px)
        self.max_range = float(max_range)
        self.grow_px = max(1, int(round(grow / self.res)))
        self.size = None                # source image (w, h)
        self.img = None                 # mono8 mosaic
        self.score = None               # quality of each painted pixel, 0 = empty
        self.n0 = self.e0 = 0.0         # north and east of pixel (0, 0)
        self.frames = 0

    # -------------------------------------------------------------- frames

    def _setup(self, w, h):
        self.size = (w, h)
        self.map1, self.map2 = cv2.initUndistortRectifyMap(
            self.K, self.D, None, self.K, (w, h), cv2.CV_16SC2)
        # 255 at the principal point down to 1 in the corners, 0 where the
        # undistorted image has no source pixels.
        u, v = np.meshgrid(np.arange(w), np.arange(h))
        r = np.hypot(u - self.K[0, 2], v - self.K[1, 2])
        score = 1.0 + 254.0 * (1.0 - r / r.max())
        valid = cv2.remap(np.full((h, w), 255, np.uint8), self.map1, self.map2,
                          cv2.INTER_NEAREST, borderValue=0) > 0
        self.src_score = np.where(valid, score, 0).astype(np.uint8)
        self.K_inv = np.linalg.inv(self.K)

    def add(self, gray, R_wc, c):
        """Paint one frame. R_wc, c: camera pose, NED, ground at z = 0."""
        h_img, w_img = gray.shape[:2]
        if self.size != (w_img, h_img):
            self._setup(w_img, h_img)
        height = -float(c[2])
        if height <= 0.05:
            return False

        # Ground footprint of the image corners, held within max_range heights.
        corners = np.array([[0, 0, 1], [w_img, 0, 1], [w_img, h_img, 1], [0, h_img, 1]], float)
        rays = (R_wc @ (self.K_inv @ corners.T)).T
        reach = self.max_range * height
        pts = []
        for ray in rays:
            horiz = ray[:2] / max(np.linalg.norm(ray[:2]), 1e-9)
            if ray[2] > 1e-6:
                pts.append(c[:2] + height / ray[2] * ray[:2])
            else:                                        # at or above the horizon
                pts.append(c[:2] + 1e6 * horiz)
        pts = np.clip(np.array(pts), c[:2] - reach, c[:2] + reach)
        n_lo, e_lo = pts.min(axis=0)
        n_hi, e_hi = pts.max(axis=0)
        self._fit(n_lo, n_hi, e_lo, e_hi)

        r = self.res
        rows, cols = self.img.shape
        r_lo = max(int(math.floor((self.n0 - n_hi) / r)), 0)
        r_hi = min(int(math.ceil((self.n0 - n_lo) / r)) + 1, rows)
        c_lo = max(int(math.floor((e_lo - self.e0) / r)), 0)
        c_hi = min(int(math.ceil((e_hi - self.e0) / r)) + 1, cols)
        if r_hi <= r_lo or c_hi <= c_lo:
            return False

        # Window pixel (x, y) -> ground (N, E, 1) -> camera -> undistorted pixel.
        A = np.array([[0.0, -r, self.n0 - r * r_lo],
                      [r, 0.0, self.e0 + r * c_lo],
                      [0.0, 0.0, 1.0]])
        R_cw = R_wc.T
        G = np.column_stack([R_cw[:, 0], R_cw[:, 1], -R_cw @ c]) @ A
        M = self.K @ G
        size = (c_hi - c_lo, r_hi - r_lo)
        und = cv2.remap(gray, self.map1, self.map2, cv2.INTER_LINEAR)
        flags = cv2.WARP_INVERSE_MAP
        warped = cv2.warpPerspective(und, M, size, flags=flags | cv2.INTER_LINEAR, borderValue=0)
        score = cv2.warpPerspective(self.src_score, M, size, flags=flags | cv2.INTER_NEAREST, borderValue=0)

        # A homography also maps ground behind the camera into the image: drop it.
        y, x = np.ogrid[:size[1], :size[0]]
        front = G[2, 0] * x + G[2, 1] * y + G[2, 2] > 1e-3

        win = (slice(r_lo, r_hi), slice(c_lo, c_hi))
        better = front & (score > 0) & (score >= self.score[win])
        self.img[win][better] = warped[better]
        self.score[win][better] = score[better]
        self.frames += 1
        return True

    def _fit(self, n_lo, n_hi, e_lo, e_hi):
        """Grow the canvas to hold a box of ground, up to max_px a side."""
        r, g = self.res, self.grow_px
        if self.img is None:
            self.n0 = n_hi + g * r
            self.e0 = e_lo - g * r
            rows = min(int(math.ceil((n_hi - n_lo) / r)) + 2 * g, self.max_px)
            cols = min(int(math.ceil((e_hi - e_lo) / r)) + 2 * g, self.max_px)
            self.img = np.zeros((rows, cols), np.uint8)
            self.score = np.zeros((rows, cols), np.uint8)
            return
        rows, cols = self.img.shape
        top = self._extra(math.ceil((n_hi - self.n0) / r), g)
        bottom = self._extra(math.ceil((self.n0 - n_lo) / r) + 1 - rows, g)
        left = self._extra(math.ceil((self.e0 - e_lo) / r), g)
        right = self._extra(math.ceil((e_hi - self.e0) / r) + 1 - cols, g)
        top, bottom = self._cap(top, bottom, rows)
        left, right = self._cap(left, right, cols)
        if top or bottom or left or right:
            pad = ((top, bottom), (left, right))
            self.img = np.pad(self.img, pad)
            self.score = np.pad(self.score, pad)
            self.n0 += top * r
            self.e0 -= left * r

    @staticmethod
    def _extra(need, grow):
        return max(int(need), grow) if need > 0 else 0

    def _cap(self, a, b, now):
        room = max(self.max_px - now, 0)
        if a + b <= room:
            return a, b
        a2 = min(a, room - min(b, room // 2))
        return a2, min(b, room - a2)

    # ------------------------------------------------------------- output

    def pixel(self, n, e):
        """Mosaic pixel (column, row) of a ground point."""
        return (e - self.e0) / self.res, (self.n0 - n) / self.res

    def render(self, trail=None, here=None, max_px=0):
        """BGR picture of the mosaic, north up.

        trail   (k, 2) north, east points drawn as a line
        here    (north, east, yaw) drawn as a dot with a heading tick
        max_px  shrink so the longer side is at most this (0 = full size)
        """
        if self.img is None:
            return None
        rows, cols = self.img.shape
        s = 1.0
        if max_px and max(rows, cols) > max_px:
            s = max_px / max(rows, cols)
            out = cv2.resize(self.img, (max(1, round(cols * s)), max(1, round(rows * s))),
                             interpolation=cv2.INTER_AREA)
        else:
            out = self.img
        out = cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)

        def px(n, e):
            x, y = self.pixel(n, e)
            return int(round(x * s)), int(round(y * s))

        if trail is not None and len(trail) > 1:
            line = np.array([px(n, e) for n, e in trail], np.int32)
            cv2.polylines(out, [line], False, (255, 200, 0), 1, cv2.LINE_AA)
        if here is not None:
            n, e, yaw = here
            tip = (n + 0.25 * math.cos(yaw), e + 0.25 * math.sin(yaw))
            cv2.line(out, px(n, e), px(*tip), (0, 0, 255), 2, cv2.LINE_AA)
            cv2.circle(out, px(n, e), 4, (0, 0, 255), -1, cv2.LINE_AA)

        # 1 m scale bar, bottom left
        bar = int(round(s / self.res))
        y0 = out.shape[0] - 12
        if bar + 20 < out.shape[1]:
            cv2.line(out, (10, y0), (10 + bar, y0), (255, 255, 255), 3)
            cv2.putText(out, '1 m', (10, y0 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1,
                        cv2.LINE_AA)
        return out

    def save(self, path):
        """Write the bare mosaic (no overlays), lossless."""
        if self.img is None:
            return False
        return bool(cv2.imwrite(path, self.img))

    def describe(self):
        rows, cols = self.img.shape
        return (f'{cols}x{rows} px at {100 * self.res:.1f} cm/px; top-left pixel is '
                f'N {self.n0:.2f} m, E {self.e0:.2f} m')
