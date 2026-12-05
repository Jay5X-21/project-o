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


def platform_layout(ids, offset, rotations_deg=(0.0, 0.0, 0.0, 0.0)):
    """Plus-pattern layout: ids and rotations_deg are [front, right, back, left].

    Marker centres sit `offset` metres from the platform centre (the latch).
    Each rotation is how far that marker's top edge is turned clockwise
    from the nose, seen from above: the "Rot" that tools/platform_test.py
    prints when the platform is held with its nose toward the top of the image.
    Returns {marker_id: ((x, y), rotation_deg)}.
    """
    centers = [(0.0, offset), (offset, 0.0), (0.0, -offset), (-offset, 0.0)]
    return {int(i): (c, float(r)) for i, c, r in zip(ids, centers, rotations_deg)}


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


def platform_points(detections, layout, size):
    """Corners of the visible platform markers: (platform-frame points,
    image points, used ids), or None when no platform marker is in view."""
    used = [i for i in detections if i in layout]
    if not used:
        return None
    obj = np.vstack([marker_corners(size, *layout[i]) for i in used])
    img = np.vstack([detections[i] for i in used])
    return obj, img, used


def solve_platform(detections, layout, size, K, D, max_reproj_px=3.0):
    """Pose of the platform frame in the camera frame using every visible
    platform marker at once -> (R, t, used_ids, reproj_err_px) or None.

    A large reprojection error with several markers in view usually means a
    marker's rotation or position in the layout is wrong.
    """
    points = platform_points(detections, layout, size)
    if points is None:
        return None
    obj, img, used = points

    ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None

    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    err = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)))
    if err > max_reproj_px:
        return None
    return cv2.Rodrigues(rvec)[0], tvec.reshape(3), used, err
