"""Planar ORB SLAM for a downward-looking camera (plain OpenCV, no ROS).

The ground is taken to be flat: z = 0 in the world frame. That is what lets
a single camera work without triangulation. A feature's 3D position is where
its viewing ray meets the ground, so the map is metric from the first frame;
the rangefinder keeps the scale honest as the map grows.

Frames (see geometry.py): the world is NED with z = 0 on the ground (the
drone's PX4 local frame, z down). The camera is the OpenCV optical frame.
A pose is R_wc (camera axes in world) and c (camera centre in world).

Each frame:
  1. Detect ORB features, spread over the image.
  2. Predict the pose from the last one (constant velocity), project the map
     landmarks around it, and match each feature only against landmarks that
     land near it (guided matching).
  3. PnP + RANSAC on the matches gives the camera pose. Its tilt is pulled
     toward the flight controller's roll/pitch (a flat map alone lets tilt
     drift, and tilt error reads as position error), then heading and
     position are re-solved with that tilt held.
  4. When the view has moved on (a keyframe), features that matched nothing
     become landmarks: on the platform top if their ray hits it, on the ground
     otherwise, and nowhere if they land on the parent's body.

Lost: match against every landmark near the last pose, or take the pose from
the parent's platform tags.

Loop closure: every few frames the frame is matched against old landmarks
only. If they put the camera somewhere else than the tracked pose, or if the
platform tags do, the pose jumps to that fix and the error is spread back over
the landmarks made since (linearly by keyframe), like a one-shot pose graph.
"""

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

# Platform frame (x right, y nose, z up) -> NED for a platform whose nose points north.
_PLATFORM_TO_NED = np.array([[0.0, 1.0, 0.0],
                             [1.0, 0.0, 0.0],
                             [0.0, 0.0, -1.0]])


@dataclass
class SlamParams:
    # Features
    n_features: int = 1000          # ORB features kept per frame
    fast_threshold: int = 12        # lower finds more corners on low-contrast ground
    n_levels: int = 8               # ORB pyramid levels (x1.2 each): more matches across heights,
                                    # but coarse levels place corners less precisely
    grid_cols: int = 8              # features are spread over grid_cols x grid_rows cells
    grid_rows: int = 6
    # Tracking
    match_radius_px: float = 40.0   # guided matching window around each predicted landmark
    max_hamming: int = 64           # ORB descriptor distance accepted as a match
    ratio: float = 0.85             # best match must beat the second best by this ratio
    ransac_px: float = 3.0          # PnP inlier threshold
    min_inliers: int = 20           # fewer = tracking failed
    max_tilt_deg: float = 45.0      # reject poses tilted further than this
    tilt_gain: float = 0.2          # per frame, pull the tilt this far toward the flight
                                    # controller's roll/pitch (a flat map alone lets tilt drift)
    # Mapping
    kf_inliers: int = 150           # new keyframe when tracked inliers fall below this,
    kf_distance: float = 0.2        # or the camera moved this fraction of its height,
    kf_yaw_deg: float = 15.0        # or turned this much
    kf_min_frames: int = 3          # frames between keyframes, at least
    new_point_gap_px: float = 8.0   # no new landmark this close to an existing one
    max_landmarks: int = 30000
    cull_after: int = 8             # a landmark predicted in view this many times
    cull_ratio: float = 0.25        # and matched less often than this is removed,
    cull_keep_found: int = 10       # unless it has been matched this many times already
    range_gain: float = 0.3         # pull keyframe heights this far toward the rangefinder (0 = off)
    range_gate: float = 0.2         # ignore the rangefinder when it disagrees by more than this fraction
    # Initialisation and recovery
    init_min_height: float = 0.3    # camera height above the ground before mapping starts
    init_max_tilt_deg: float = 15.0
    init_min_features: int = 150
    reloc_radius: float = 3.0       # when lost, look for landmarks this far from the last pose
    reloc_min_inliers: int = 30
    reinit_after: float = 3.0       # lost this long: start a new map from the flight controller's pose
    # Loop closure against old landmarks
    loop_every: int = 10            # frames between checks (0 = off)
    loop_kf_gap: int = 15           # "old" = made at least this many keyframes ago
    loop_min_inliers: int = 40
    loop_min_dist: float = 0.05     # smaller disagreements are left alone
    loop_max_dist: float = 1.5      # larger ones are treated as false matches
    # Parent platform
    platform_height: float = 0.15   # platform top above the ground, parent landed
    platform_half_size: float = 0.08
    parent_radius: float = 0.35     # no ground landmarks within this of the platform centre
    tag_max_px: float = 2.0         # tag fit error accepted, pixels
    tag_min_px: float = 10.0        # ignore markers smaller than this in the image
    tag_pnp_px: float = 40.0        # trust a full PnP's tilt only for markers at least this big
    anchor_samples: int = 10        # tag sightings averaged to place the platform in a map started without them
    tag_gap: float = 1.0            # tags back after this long out of view = a loop to close


@dataclass
class SlamResult:
    state: str                      # waiting, tracking, lost
    ok: bool = False                # a pose for this frame
    R_wc: np.ndarray = None
    c: np.ndarray = None            # camera centre, NED, z = -height above ground
    inliers: int = 0
    matches: int = 0
    landmarks: int = 0
    keyframe: bool = False
    loop_closed: str = ''           # '', 'map' or 'tags'
    correction: float = 0.0         # size of the loop-closure jump, metres
    tags_used: bool = False
    features: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    inlier_uv: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    new_uv: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))


@dataclass
class _Track:
    R_wc: np.ndarray
    c: np.ndarray
    visible: np.ndarray             # landmarks predicted in view
    visible_uv: np.ndarray
    feat: np.ndarray                # inlier features
    lm: np.ndarray                  # their landmarks
    matches: int = 0


def tilt(R_wc):
    """Angle between the camera's optical axis and straight down (radians)."""
    return math.acos(max(-1.0, min(1.0, R_wc[2, 2])))


def yaw_between(R_a, R_b):
    """Rotation about world z that takes R_b to R_a (radians)."""
    R = R_a @ R_b.T
    return math.atan2(R[1, 0], R[0, 0])


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def blend_tilt(R_wc, R_ref, gain):
    """Turn R_wc about a horizontal axis so its tilt moves the fraction gain
    toward R_ref's, leaving its heading alone."""
    g, g_ref = R_wc[2, :], R_ref[2, :]                # world down, in the camera frame
    axis = np.cross(g, g_ref)
    s = np.linalg.norm(axis)
    if s < 1e-9:
        return R_wc
    angle = gain * math.atan2(s, float(g @ g_ref))
    return R_wc @ cv2.Rodrigues(axis / s * angle)[0].T


class GroundSlam:

    def __init__(self, K, D, params=None):
        self.K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        self.D = np.asarray(D, dtype=np.float64).reshape(-1)
        self.p = params or SlamParams()
        self.orb = cv2.ORB_create(nfeatures=3 * self.p.n_features, nlevels=self.p.n_levels,
                                  fastThreshold=self.p.fast_threshold)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.w = self.h = None

        # Platform pose in the world (R_wp, t_wp). A map started from a tag view
        # is built around it; otherwise it is averaged from the first sightings.
        self.anchor = None
        self.anchor_yaw = 0.0
        self.anchor_confirmed = False
        self._anchor_yaw, self._anchor_t = [], []
        self.last_tag_stamp = None      # tags seen
        self.last_tag_used = None       # tags used to set the pose

        self.resets = 0
        self.frame = 0
        self.reset_map()

    # ------------------------------------------------------------------ map

    def reset_map(self):
        self.pts = np.zeros((0, 3))
        self.desc = np.zeros((0, 32), np.uint8)
        self.seen = np.zeros(0, np.int32)
        self.found = np.zeros(0, np.int32)
        self.kf_of = np.zeros(0, np.int32)
        self.n_kf = 0
        self.tag_kf = 0                 # last keyframe made while the tags set the pose
        self.state = 'waiting'
        self.R_wc = self.c = None
        self.vel = np.zeros(3)
        self.stamp = None
        self.lost_since = None
        self.kf_R = self.kf_c = None
        self.frames_since_kf = 0

    def landmarks_ned(self):
        return self.pts.copy()

    # ------------------------------------------------------------ geometry

    def _rays(self, xy):
        """Viewing rays (camera frame, z = 1) of distorted pixel positions."""
        n = cv2.undistortPoints(xy.reshape(-1, 1, 2).astype(np.float64), self.K, self.D)
        n = n.reshape(-1, 2)
        return np.hstack([n, np.ones((len(n), 1))])

    def _view_radius(self, c):
        """Ground radius around the camera that can be in view."""
        half_diag = math.hypot(self.w / 2.0 / self.K[0, 0], self.h / 2.0 / self.K[1, 1])
        return 1.3 * max(-c[2], 0.1) * half_diag + 0.3

    def _near(self, c, radius):
        if not len(self.pts):
            return np.zeros(0, np.int64)
        d2 = np.sum((self.pts[:, :2] - c[:2]) ** 2, axis=1)
        return np.nonzero(d2 < radius * radius)[0]

    def _project(self, idx, R_wc, c):
        """Landmarks of idx that are in view from (R_wc, c), and their pixels."""
        if not len(idx):
            return idx, np.zeros((0, 2))
        P = (self.pts[idx] - c) @ R_wc          # camera frame
        z = P[:, 2]
        front = z > 0.05
        zs = np.where(front, z, 1.0)
        u = self.K[0, 0] * P[:, 0] / zs + self.K[0, 2]
        v = self.K[1, 1] * P[:, 1] / zs + self.K[1, 2]
        m = 30.0  # pinhole pre-filter margin; distortion moves edge pixels by ~10 px
        keep = front & (u > -m) & (u < self.w + m) & (v > -m) & (v < self.h + m)
        idx = idx[keep]
        if not len(idx):
            return idx, np.zeros((0, 2))
        rvec, tvec = self._to_rt(R_wc, c)
        uv = cv2.projectPoints(self.pts[idx], rvec, tvec, self.K, self.D)[0].reshape(-1, 2)
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < self.w) & (uv[:, 1] >= 0) & (uv[:, 1] < self.h)
        return idx[inside], uv[inside]

    @staticmethod
    def _to_rt(R_wc, c):
        R_cw = R_wc.T
        return cv2.Rodrigues(R_cw)[0], (-R_cw @ c).reshape(3, 1)

    @staticmethod
    def _from_rt(rvec, tvec):
        R_cw = cv2.Rodrigues(rvec)[0]
        return R_cw.T, (-R_cw.T @ tvec.reshape(3))

    def _sane(self, R_wc, c):
        return 0.05 < -c[2] < 30.0 and tilt(R_wc) < math.radians(self.p.max_tilt_deg)

    def _near_parent(self, c):
        if self.anchor is None:
            return False
        reach = self.p.parent_radius + self.p.platform_half_size
        return np.linalg.norm(c[:2] - self.anchor[1][:2]) < reach

    # ------------------------------------------------------------ features

    def _features(self, gray):
        kps = self.orb.detect(gray, None)
        if not kps:
            return np.zeros((0, 2)), np.zeros((0, 32), np.uint8)
        # Keep the strongest few per grid cell so the features cover the image.
        gx, gy = self.p.grid_cols, self.p.grid_rows
        per_cell = max(1, self.p.n_features // (gx * gy))
        xy = np.array([k.pt for k in kps])
        resp = np.array([k.response for k in kps])
        cell = (np.minimum((xy[:, 0] * gx / self.w).astype(int), gx - 1)
                + gx * np.minimum((xy[:, 1] * gy / self.h).astype(int), gy - 1))
        order = np.lexsort((-resp, cell))
        sorted_cell = cell[order]
        rank = np.arange(len(order)) - np.searchsorted(sorted_cell, sorted_cell)
        kps = [kps[i] for i in order[rank < per_cell]]
        kps, desc = self.orb.compute(gray, kps)
        if desc is None or not kps:
            return np.zeros((0, 2)), np.zeros((0, 32), np.uint8)
        return np.array([k.pt for k in kps], dtype=np.float64), desc

    # ------------------------------------------------------------ matching

    def _match(self, xy, desc, idx, uv, radius):
        """Feature/landmark pairs whose descriptors match, where the feature is
        within radius px of the landmark's predicted pixel. One feature per landmark."""
        if not len(idx) or not len(xy):
            return np.zeros(0, np.int64), np.zeros(0, np.int64)
        a = xy.astype(np.float32)
        b = uv.astype(np.float32)
        d2 = (a * a).sum(1)[:, None] + (b * b).sum(1)[None, :] - 2.0 * (a @ b.T)
        mask = (d2 < radius * radius).astype(np.uint8)
        return self._filter(self.matcher.knnMatch(desc, self.desc[idx], k=2, mask=mask), idx)

    def _match_all(self, desc, idx):
        if not len(idx) or not len(desc):
            return np.zeros(0, np.int64), np.zeros(0, np.int64)
        return self._filter(self.matcher.knnMatch(desc, self.desc[idx], k=2), idx,
                            ratio=min(self.p.ratio, 0.8))

    def _filter(self, knn, idx, ratio=None):
        ratio = ratio or self.p.ratio
        q, t, d = [], [], []
        for m in knn:
            if not m:
                continue
            best = m[0]
            if best.distance > self.p.max_hamming:
                continue
            if len(m) > 1 and best.distance > ratio * m[1].distance:
                continue
            q.append(best.queryIdx)
            t.append(best.trainIdx)
            d.append(best.distance)
        if not q:
            return np.zeros(0, np.int64), np.zeros(0, np.int64)
        q, t, d = np.array(q), np.array(t), np.array(d)
        order = np.argsort(d, kind='stable')
        _, first = np.unique(t[order], return_index=True)
        keep = order[first]
        return q[keep], idx[t[keep]]

    # ---------------------------------------------------------------- PnP

    def _pnp(self, obj, img, guess=None, iters=200):
        """RANSAC PnP + LM refinement -> (R_wc, c, inlier indices) or None."""
        if len(obj) < max(6, self.p.min_inliers):
            return None
        obj = np.ascontiguousarray(obj, dtype=np.float64)
        img = np.ascontiguousarray(img, dtype=np.float64)
        if guess is not None:
            rvec, tvec = self._to_rt(*guess)
            ok, rvec, tvec, inl = cv2.solvePnPRansac(
                obj, img, self.K, self.D, rvec, tvec, useExtrinsicGuess=True,
                iterationsCount=iters, reprojectionError=self.p.ransac_px,
                confidence=0.999, flags=cv2.SOLVEPNP_ITERATIVE)
        else:
            ok, rvec, tvec, inl = cv2.solvePnPRansac(
                obj, img, self.K, self.D, iterationsCount=iters,
                reprojectionError=self.p.ransac_px, confidence=0.999,
                flags=cv2.SOLVEPNP_AP3P)
        if not ok or inl is None or len(inl) < self.p.min_inliers:
            return None
        inl = inl.ravel()
        rvec, tvec = cv2.solvePnPRefineLM(obj[inl], img[inl], self.K, self.D, rvec, tvec)
        err = np.linalg.norm(
            cv2.projectPoints(obj, rvec, tvec, self.K, self.D)[0].reshape(-1, 2) - img, axis=1)
        inl = np.nonzero(err < self.p.ransac_px)[0]
        if len(inl) < self.p.min_inliers:
            return None
        R_wc, c = self._from_rt(rvec, tvec)
        return R_wc, c, inl

    def _refine_4dof(self, obj, xy, R_wc, c):
        """Heading and position by Gauss-Newton, holding the tilt of R_wc."""
        m = self._rays(xy)[:, :2].reshape(-1)

        def residual(x):
            P = (obj - x[1:]) @ (_rot_z(x[0]) @ R_wc)
            if np.any(P[:, 2] < 0.02):
                return None
            return (P[:, :2] / P[:, 2:3]).reshape(-1) - m

        x = np.concatenate([[0.0], c])
        for _ in range(5):
            r = residual(x)
            if r is None:
                return R_wc, c
            J = np.empty((len(r), 4))
            for k in range(4):
                dx = np.zeros(4)
                dx[k] = 1e-6
                rk = residual(x + dx)
                if rk is None:
                    return R_wc, c
                J[:, k] = (rk - r) / 1e-6
            step = np.linalg.lstsq(J, -r, rcond=None)[0]
            x = x + step
            if np.linalg.norm(step) < 1e-7:
                break
        return _rot_z(x[0]) @ R_wc, x[1:]

    def _track_from(self, xy, desc, R_wc, c, radius, R_ref=None):
        visible, uv = self._project(self._near(c, self._view_radius(c)), R_wc, c)
        if len(visible) < self.p.min_inliers:
            return None
        fi, li = self._match(xy, desc, visible, uv, radius)
        if len(fi) < self.p.min_inliers:
            return None
        sol = self._pnp(self.pts[li], xy[fi], guess=(R_wc, c))
        if sol is None:
            return None
        R_new, c_new, inl = sol
        if R_ref is not None and self.p.tilt_gain > 0:
            R_new = blend_tilt(R_new, R_ref, self.p.tilt_gain)
            R_new, c_new = self._refine_4dof(self.pts[li[inl]], xy[fi[inl]], R_new, c_new)
        if not self._sane(R_new, c_new):
            return None
        return _Track(R_new, c_new, visible, uv, fi[inl], li[inl], matches=len(fi))

    # --------------------------------------------------------------- tags
    #
    # The platform tags are small. Seen from more than ~0.5 m, a full 6-DoF
    # PnP on them can get the tilt wrong by tens of degrees (the planar pose
    # ambiguity), which puts the camera tens of cm off sideways. They do pin
    # down heading and position well. So the camera's tilt comes from the map
    # (or the flight controller), the parent is assumed to sit level, and the
    # tags only solve heading and position: four unknowns.

    @staticmethod
    def _marker_px(tags):
        """Mean side length of the visible markers, pixels."""
        img = tags[1].reshape(-1, 4, 2)
        return float(np.linalg.norm(img - np.roll(img, 1, axis=1), axis=2).mean())

    def _usable(self, tags):
        return (tags is not None and len(tags[0]) >= 8
                and self._marker_px(tags) >= self.p.tag_min_px)

    def _tag_pose(self, tags):
        """Full PnP of the platform in the camera -> (R_cp, t_cp), only when
        the markers are big enough in the image for its tilt to be right."""
        if not self._usable(tags) or self._marker_px(tags) < self.p.tag_pnp_px:
            return None
        obj = np.ascontiguousarray(tags[0], dtype=np.float64)
        img = np.ascontiguousarray(tags[1], dtype=np.float64)
        ok, rvec, tvec = cv2.solvePnP(obj, img, self.K, self.D, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return None
        err = np.linalg.norm(
            cv2.projectPoints(obj, rvec, tvec, self.K, self.D)[0].reshape(-1, 2) - img, axis=1)
        if err.mean() > self.p.tag_max_px:
            return None
        return cv2.Rodrigues(rvec)[0], tvec.reshape(3)

    def _tag_relative(self, tags, R_wc, yaw_guesses):
        """Hold the camera's rotation at R_wc and solve the platform's heading
        and where it is relative to the camera -> (yaw, d) or None, with
        d = platform centre - camera centre (world axes)."""
        obj = np.asarray(tags[0], dtype=np.float64)
        m = cv2.undistortPoints(np.asarray(tags[1], np.float64).reshape(-1, 1, 2),
                                self.K, self.D).reshape(-1)

        def residual(x):
            P = (obj @ (_rot_z(x[0]) @ _PLATFORM_TO_NED).T + x[1:]) @ R_wc   # camera frame
            if np.any(P[:, 2] < 0.02):
                return None
            return (P[:, :2] / P[:, 2:3]).reshape(-1) - m

        def solve(yaw0):
            # Position for this heading in closed form, then Gauss-Newton on all four.
            a = (obj @ (_rot_z(yaw0) @ _PLATFORM_TO_NED).T) @ R_wc
            u, v = m[0::2], m[1::2]
            A = np.zeros((2 * len(a), 3))
            A[0::2, 0], A[0::2, 2] = 1.0, -u
            A[1::2, 1], A[1::2, 2] = 1.0, -v
            b = np.empty(2 * len(a))
            b[0::2] = u * a[:, 2] - a[:, 0]
            b[1::2] = v * a[:, 2] - a[:, 1]
            x = np.concatenate([[yaw0], R_wc @ np.linalg.lstsq(A, b, rcond=None)[0]])
            r = residual(x)
            for _ in range(8):
                if r is None:
                    return None
                J = np.empty((len(r), 4))
                for k in range(4):
                    dx = np.zeros(4)
                    dx[k] = 1e-6
                    rk = residual(x + dx)
                    if rk is None:
                        return None
                    J[:, k] = (rk - r) / 1e-6
                step = np.linalg.lstsq(J, -r, rcond=None)[0]
                x = x + step
                r = residual(x)
                if np.linalg.norm(step) < 1e-7:
                    break
            if r is None:
                return None
            return math.sqrt(np.mean(r ** 2)) * self.K[0, 0], x

        fits = [f for f in map(solve, yaw_guesses) if f is not None]
        if not fits:
            return None
        rms, x = min(fits, key=lambda f: f[0])
        if rms > self.p.tag_max_px:
            return None
        return math.atan2(math.sin(x[0]), math.cos(x[0])), x[1:]

    def _tag_fix(self, tags, R_wc):
        """Camera pose from the tags and the anchor, with the tilt of R_wc."""
        rel = self._tag_relative(tags, R_wc, [self.anchor_yaw])
        if rel is None:
            return None
        yaw, d = rel
        Rz = _rot_z(self.anchor_yaw - yaw)            # heading correction for the camera
        return Rz @ R_wc, self.anchor[1] - Rz @ d

    def _add_anchor_sample(self, yaw, t_wp, confirm=False):
        self._anchor_yaw.append(yaw)
        self._anchor_t.append(t_wp)
        self.anchor_yaw = math.atan2(np.mean(np.sin(self._anchor_yaw)), np.mean(np.cos(self._anchor_yaw)))
        self.anchor = (_rot_z(self.anchor_yaw) @ _PLATFORM_TO_NED, np.mean(self._anchor_t, axis=0))
        if confirm or len(self._anchor_t) >= self.p.anchor_samples:
            self.anchor_confirmed = True
            self.tag_kf = self.n_kf

    def _yaw_guesses(self, R_wc, tag):
        if self.anchor is not None:
            return [self.anchor_yaw]
        guesses = [math.radians(a) for a in (0.0, 90.0, 180.0, 270.0)]
        if tag is not None:
            fwd = R_wc @ tag[0][:, 1]
            guesses.insert(0, math.atan2(fwd[1], fwd[0]))
        return guesses

    # ------------------------------------------------------------ mapping

    def _add_landmarks(self, xy, desc, R_wc, c):
        """Back-project features onto the platform top or the ground."""
        if not len(xy):
            return np.zeros((0, 2))
        rays = self._rays(xy) @ R_wc.T                       # world directions
        down = rays[:, 2] / np.linalg.norm(rays, axis=1)
        ok = down > 0.3                                      # skip near-horizontal rays
        s = np.where(ok, -c[2] / np.where(ok, rays[:, 2], 1.0), 0.0)
        P = c + s[:, None] * rays
        P[:, 2] = 0.0

        if self.anchor is not None:
            R_wp, t_wp = self.anchor
            n = R_wp[:, 2]
            denom = rays @ n
            with np.errstate(divide='ignore', invalid='ignore'):
                sp = ((t_wp - c) @ n) / denom
            Pp = c + sp[:, None] * rays
            q = (Pp - t_wp) @ R_wp                            # platform frame
            on_plate = (sp > 0) & (np.max(np.abs(q[:, :2]), axis=1) < self.p.platform_half_size)
            P[on_plate] = Pp[on_plate]
            near = np.linalg.norm(P[:, :2] - t_wp[:2], axis=1) < self.p.parent_radius
            ok &= on_plate | ~near                           # the parent's body is not flat

        ok &= s > 0
        if not ok.any():
            return np.zeros((0, 2))
        n_new = int(ok.sum())
        self.pts = np.vstack([self.pts, P[ok]])
        self.desc = np.vstack([self.desc, desc[ok]])
        self.seen = np.concatenate([self.seen, np.zeros(n_new, np.int32)])
        self.found = np.concatenate([self.found, np.zeros(n_new, np.int32)])
        self.kf_of = np.concatenate([self.kf_of, np.full(n_new, self.n_kf, np.int32)])
        return xy[ok]

    def _keyframe(self, xy, desc, trk, prior, force=False):
        """Add a keyframe if the view has moved on. Returns the new landmarks' pixels."""
        self.frames_since_kf += 1
        h = -self.c[2]
        moved = np.linalg.norm(self.c[:2] - self.kf_c[:2]) > self.p.kf_distance * h
        turned = abs(yaw_between(self.R_wc, self.kf_R)) > math.radians(self.p.kf_yaw_deg)
        few = len(trk.feat) < self.p.kf_inliers
        if not force and (self.frames_since_kf < self.p.kf_min_frames
                          or not (moved or turned or few)):
            return None

        free = np.ones(len(xy), bool)
        free[trk.feat] = False
        if len(trk.visible_uv) and free.any():
            a = xy[free].astype(np.float32)
            b = trk.visible_uv.astype(np.float32)
            d2 = (a * a).sum(1)[:, None] + (b * b).sum(1)[None, :] - 2.0 * (a @ b.T)
            close = d2.min(axis=1) < self.p.new_point_gap_px ** 2
            free[np.nonzero(free)[0][close]] = False

        # Back-project from a height pulled toward the rangefinder, unless it
        # disagrees (bad reading, or it is seeing the parent).
        c = self.c.copy()
        if prior is not None and self.p.range_gain > 0 and not self._near_parent(c):
            h_range = -prior[1][2]
            if abs(h_range - h) < self.p.range_gate * h:
                c[2] = -(h + self.p.range_gain * (h_range - h))

        self.n_kf += 1
        new_uv = self._add_landmarks(xy[free], desc[free], self.R_wc, c)
        self.kf_R, self.kf_c = self.R_wc.copy(), self.c.copy()
        self.frames_since_kf = 0
        self._cull()
        return new_uv

    def _cull(self):
        p = self.p
        bad = ((self.seen >= p.cull_after) & (self.found < p.cull_ratio * self.seen)
               & (self.found < p.cull_keep_found))
        excess = len(self.pts) - int(bad.sum()) - p.max_landmarks
        if excess > 0:
            score = self.found / (self.seen + 1.0)
            score[bad] = -1.0
            bad[np.argsort(score, kind='stable')[:int(bad.sum()) + excess]] = True
        if bad.any():
            keep = ~bad
            self.pts, self.desc = self.pts[keep], self.desc[keep]
            self.seen, self.found, self.kf_of = self.seen[keep], self.found[keep], self.kf_of[keep]

    # -------------------------------------------------------- loop closure

    def _close_loop(self, R_fix, c_fix, kf_ref):
        """Move the pose to a fix, and spread the error over the landmarks made
        after keyframe kf_ref: none for those made then, all of it for the newest."""
        dyaw = yaw_between(R_fix, self.R_wc)
        shift = c_fix[:2] - self.c[:2]
        span = max(self.n_kf - kf_ref, 1)
        a = np.clip((self.kf_of - kf_ref) / span, 0.0, 1.0)
        rel = self.pts[:, :2] - self.c[:2]
        cos, sin = np.cos(a * dyaw), np.sin(a * dyaw)
        self.pts[:, 0] = self.c[0] + cos * rel[:, 0] - sin * rel[:, 1] + a * shift[0]
        self.pts[:, 1] = self.c[1] + sin * rel[:, 0] + cos * rel[:, 1] + a * shift[1]
        # Landmarks on the platform top were made next to the anchor: leave their height alone.
        self.R_wc, self.c = R_fix, c_fix
        self.kf_R, self.kf_c = R_fix.copy(), c_fix.copy()
        self.vel[:] = 0.0

    def _check_map_loop(self, xy, desc, R_ref):
        """Match against old landmarks only: if they put the camera elsewhere, close the loop."""
        old = self._near(self.c, self._view_radius(self.c) + self.p.loop_max_dist)
        old = old[self.kf_of[old] <= self.n_kf - self.p.loop_kf_gap]
        if len(old) < self.p.loop_min_inliers:
            return None
        fi, li = self._match_all(desc, old)
        if len(fi) < self.p.loop_min_inliers:
            return None
        sol = self._pnp(self.pts[li], xy[fi], iters=300)
        if sol is None:
            return None
        R_fix, c_fix, inl = sol
        if R_ref is not None and self.p.tilt_gain > 0:
            # Same tilt as the tracked pose: a disagreement should be position and heading.
            R_fix, c_fix = self._refine_4dof(self.pts[li[inl]], xy[fi[inl]],
                                             blend_tilt(R_fix, self.R_wc, 1.0), c_fix)
        dist = np.linalg.norm(c_fix[:2] - self.c[:2])
        if (len(inl) < self.p.loop_min_inliers or len(inl) < 0.3 * len(fi)
                or not self._sane(R_fix, c_fix)
                or not self.p.loop_min_dist < dist < self.p.loop_max_dist):
            return None
        kf_ref = int(np.median(self.kf_of[li[inl]]))
        self._close_loop(R_fix, c_fix, kf_ref)
        return dist

    # ------------------------------------------------------- init / recovery

    def _init(self, xy, desc, stamp, prior, tags):
        if prior is None or len(xy) < self.p.init_min_features:
            return False
        R_wc, c = prior[0].copy(), prior[1].copy()
        if tilt(R_wc) > math.radians(self.p.init_max_tilt_deg):
            return False
        anchor = None
        if tags is not None and self.anchor_confirmed:
            fix = self._tag_fix(tags, R_wc)            # restarting next to a known platform
            if fix is None:
                return False
            R_wc, c = fix
        elif tags is not None:
            # Over the parent the rangefinder sees the platform, not the ground:
            # take the height from the tags (the tilt stays the flight controller's).
            rel = self._tag_relative(tags, R_wc, self._yaw_guesses(R_wc, self._tag_pose(tags)))
            if rel is None:
                return False
            c[2] = -self.p.platform_height - rel[1][2]
            anchor = (rel[0], c + rel[1])
        elif self.last_tag_stamp is not None and stamp - self.last_tag_stamp < 1.0:
            return False                               # tags just left the view: wait for them
        if -c[2] < self.p.init_min_height:
            return False

        self.R_wc, self.c, self.stamp = R_wc, c, stamp
        self.vel[:] = 0.0
        self.n_kf += 1
        if anchor is not None:
            self._add_anchor_sample(*anchor, confirm=True)   # the map is built around it
        if tags is not None:
            self.last_tag_used = stamp
        self._add_landmarks(xy, desc, R_wc, c)
        self.kf_R, self.kf_c = R_wc.copy(), c.copy()
        self.frames_since_kf = 0
        self.state = 'tracking'
        self.lost_since = None
        return True

    def _relocalize(self, xy, desc, tags, prior):
        R_ref = prior[0] if prior is not None else None
        if tags is not None and self.anchor is not None:
            fix = self._tag_fix(tags, R_ref if R_ref is not None else self.R_wc)
            if fix is not None:
                trk = self._track_from(xy, desc, fix[0], fix[1], 2.5 * self.p.match_radius_px, R_ref)
                if trk is not None:
                    return trk
                return _Track(fix[0], fix[1], np.zeros(0, np.int64), np.zeros((0, 2)),
                              np.zeros(0, np.int64), np.zeros(0, np.int64))
        if self.c is None:
            return None
        near = self._near(self.c, self.p.reloc_radius)
        fi, li = self._match_all(desc, near)
        if len(fi) < self.p.reloc_min_inliers:
            return None
        sol = self._pnp(self.pts[li], xy[fi], iters=500)
        if sol is None or len(sol[2]) < self.p.reloc_min_inliers or not self._sane(sol[0], sol[1]):
            return None
        return self._track_from(xy, desc, sol[0], sol[1], self.p.match_radius_px, R_ref)

    # ---------------------------------------------------------------- frame

    def process(self, gray, stamp, prior=None, tags=None):
        """Run one frame.

        gray    8-bit image
        stamp   capture time in seconds
        prior   (R_wc, c) from the flight controller: attitude, local position,
                and c[2] = -(rangefinder height) adjusted for the lens offset.
                None when stale. Used to start the map and to check its scale.
        tags    (obj, img): platform-frame corners of the visible platform
                markers and their pixels, or None
        """
        self.h, self.w = gray.shape[:2]
        self.frame += 1
        xy, desc = self._features(gray)
        if not self._usable(tags):
            tags = None
        if tags is not None:
            self.last_tag_stamp = stamp
        out = SlamResult(state=self.state, features=xy)

        if self.state == 'waiting':
            if self._init(xy, desc, stamp, prior, tags):
                out.state, out.ok, out.keyframe = self.state, True, True
                out.R_wc, out.c = self.R_wc.copy(), self.c.copy()
                out.tags_used = tags is not None
                out.new_uv = xy
            out.landmarks = len(self.pts)
            return out

        trk = None
        if self.state == 'tracking':
            dt = stamp - self.stamp
            c_pred = self.c + self.vel * dt if 0.0 < dt < 0.5 else self.c
            R_ref = prior[0] if prior is not None else None
            trk = self._track_from(xy, desc, self.R_wc, c_pred, self.p.match_radius_px, R_ref)
            if trk is None:
                trk = self._track_from(xy, desc, self.R_wc, c_pred, 3.0 * self.p.match_radius_px, R_ref)
        if trk is None:
            trk = self._relocalize(xy, desc, tags, prior)

        if trk is None:
            if self.lost_since is None:
                self.lost_since = stamp
            self.state = 'lost'
            if stamp - self.lost_since > self.p.reinit_after and prior is not None:
                self.resets += 1
                self.reset_map()
                self._init(xy, desc, stamp, prior, tags)
            out.state = self.state
            out.landmarks = len(self.pts)
            return out

        if self.state == 'lost' or self.stamp is None:
            self.vel[:] = 0.0
        elif 0.0 < stamp - self.stamp < 0.5:
            v = (trk.c - self.c) / (stamp - self.stamp)
            self.vel = 0.5 * self.vel + 0.5 * np.clip(v, -5.0, 5.0)
        self.state, self.lost_since = 'tracking', None
        self.seen[trk.visible] += 1
        self.found[trk.lm] += 1
        self.R_wc, self.c, self.stamp = trk.R_wc, trk.c, stamp

        # Platform tags. Next to the parent they beat the map, so they set the
        # pose. Back in view after a while, they close the loop: the drift is
        # spread over the landmarks made since the tags were last in view.
        fix = self._tag_fix(tags, self.R_wc) if tags is not None and self.anchor_confirmed else None
        if fix is not None:
            R_fix, c_fix = fix
            dist = np.linalg.norm(c_fix[:2] - self.c[:2])
            returning = self.last_tag_used is None or stamp - self.last_tag_used > self.p.tag_gap
            if returning and dist > self.p.loop_min_dist:
                self._close_loop(R_fix, c_fix, self.tag_kf)
                out.loop_closed, out.correction = 'tags', float(dist)
            else:
                self.R_wc, self.c = R_fix, c_fix
            self.last_tag_used = stamp
            out.tags_used = True
        elif tags is not None and not self.anchor_confirmed:
            rel = self._tag_relative(tags, self.R_wc, self._yaw_guesses(self.R_wc, self._tag_pose(tags)))
            if rel is not None:
                self._add_anchor_sample(rel[0], self.c + rel[1])
        elif tags is None and self.p.loop_every and self.frame % self.p.loop_every == 0:
            dist = self._check_map_loop(xy, desc, prior[0] if prior is not None else None)
            if dist is not None:
                out.loop_closed, out.correction = 'map', float(dist)

        new_uv = self._keyframe(xy, desc, trk, prior, force=not len(trk.feat))
        if out.tags_used:
            self.tag_kf = self.n_kf
        out.state, out.ok = self.state, True
        out.R_wc, out.c = self.R_wc.copy(), self.c.copy()
        out.inliers, out.matches = len(trk.feat), trk.matches
        out.inlier_uv = xy[trk.feat]
        if new_uv is not None:
            out.keyframe, out.new_uv = True, new_uv
        out.landmarks = len(self.pts)
        return out
