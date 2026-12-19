"""ArUco detection and pose estimation (plain OpenCV, no ROS).

Works on both the OpenCV 4.5 shipped with Ubuntu 22.04 and the newer
ArucoDetector API (4.7+).
"""

import json

import cv2
import numpy as np


def load_calibration(path):
    """Load K and dist from the JSON written by tools/calibration/calibration.py."""
    with open(path) as f:
        c = json.load(f)
    return np.array(c['K'], dtype=float).reshape(3, 3), np.array(c['dist'], dtype=float).reshape(-1)


def marker_corners(size, center=(0.0, 0.0), rotation_deg=0.0):
    """Corners of a marker in its own (or the platform) frame, in OpenCV's
    corner order: top-left, top-right, bottom-right, bottom-left. z = 0.

    rotation_deg turns the marker clockwise as seen from above (the camera
    side), so 90 means the marker's top edge faces +x (right).
    """
    h = size / 2.0
    corners = np.array([[-h, h], [h, h], [h, -h], [-h, -h]], dtype=np.float64)
    a = -np.radians(rotation_deg)  # clockwise seen from +z
    rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    xy = corners @ rot.T + np.asarray(center, dtype=np.float64)
    return np.hstack([xy, np.zeros((4, 1))])


def platform_layout(ids, offset, size, rotations_deg=(0.0, 0.0, 0.0, 0.0)):
    """Plus-pattern layout: ids and rotations_deg are [front, right, back, left].

    Marker centres sit `offset` metres from the platform centre (the latch).
    Each rotation is how far that marker's top edge is turned clockwise
    from the nose, seen from above: the "Rot" that tools/platform_test.py
    prints when the platform is held with its nose toward the top of the image.
    Platform frame: x = right, y = nose, origin at the latch.
    Returns {marker_id: ((x, y), rotation_deg, size)}.
    """
    centers = [(0.0, offset), (offset, 0.0), (0.0, -offset), (-offset, 0.0)]
    return {int(i): (c, float(r), float(size)) for i, c, r in zip(ids, centers, rotations_deg)}


def add_side_markers(layout, ids, offset, size, rotations_deg=(0.0, 0.0)):
    """A copy of `layout` plus the pair of larger markers left of the plus.

    ids and rotations_deg are [front, back]. offset is [left, along]: both
    centres sit offset[0] metres left of the latch (-x), the front one
    offset[1] metres toward the nose (+y) and the back one as far toward
    the tail. Rotations as in platform_layout.
    """
    left, along = (float(v) for v in offset)
    centers = [(-left, along), (-left, -along)]
    ids = [int(i) for i in ids]
    clash = sorted(set(ids) & set(layout))
    if clash or len(set(ids)) != len(ids):
        raise ValueError(f'side marker ids {ids} must differ from each other '
                         f'and from the plus ids {sorted(layout)}')
    out = dict(layout)
    for i, c, r in zip(ids, centers, rotations_deg):
        out[i] = (c, float(r), float(size))
    return out


class ArucoDetector:

    def __init__(self, dictionary_name='DICT_4X4_50'):
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
        if hasattr(cv2.aruco, 'ArucoDetector'):
            detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
            self._detect = detector.detectMarkers
        else:
            params = cv2.aruco.DetectorParameters_create()
            self._detect = lambda img: cv2.aruco.detectMarkers(img, dictionary, parameters=params)

    def detect(self, gray):
        """Returns {marker_id: 4x2 image corners}."""
        corners, ids, _ = self._detect(gray)
        if ids is None:
            return {}
        return {int(i): c.reshape(4, 2).astype(np.float64) for i, c in zip(ids.flatten(), corners)}


def solve_marker(image_corners, size, K, D):
    """Pose of a single marker in the camera frame -> (R, t) or None."""
    ok, rvec, tvec = cv2.solvePnP(marker_corners(size), image_corners, K, D,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    return cv2.Rodrigues(rvec)[0], tvec.reshape(3)


def platform_points(detections, layout):
    """Corners of the visible platform markers, each at its own size:
    (platform-frame points, image points, used ids), or None when no
    platform marker is in view. `layout` is from platform_layout /
    add_side_markers."""
    used = [i for i in detections if i in layout]
    if not used:
        return None
    obj = np.vstack([marker_corners(size, center, rotation)
                     for center, rotation, size in (layout[i] for i in used)])
    img = np.vstack([detections[i] for i in used])
    return obj, img, used


def solve_platform(detections, layout, K, D, max_reproj_m=0.005):
    """Pose of the platform frame in the camera frame using every visible
    platform marker at once, of any size -> (R, t, used_ids, reproj_err_px)
    or None. `layout` is from platform_layout / add_side_markers.

    A large reprojection error with several markers in view usually means a
    marker's rotation or position in the layout is wrong. The limit is in
    metres at the platform, not pixels: the same small layout error covers
    more pixels the closer the camera gets, so a pixel limit rejects every
    fit below some height. 5 mm is the old 3 px limit at 0.6 m.
    """
    points = platform_points(detections, layout)
    if points is None:
        return None
    obj, img, used = points

    ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None

    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    err = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)))
    if err * tvec[2, 0] / K[0, 0] > max_reproj_m:  # pixels -> metres at the platform's distance
        return None
    return cv2.Rodrigues(rvec)[0], tvec.reshape(3), used, err
