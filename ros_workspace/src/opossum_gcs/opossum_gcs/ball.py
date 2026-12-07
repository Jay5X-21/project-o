"""Ball detection (plain OpenCV, no ROS).

Two detectors, one per camera:

    colour  PinkDetector (parent, colour RealSense): pixels whose hue is in the pink range
            and that are saturated and bright enough; the biggest pink blob is the ball.
    shape   CircleDetector (child, greyscale camera): round blobs of about the size the
            ball should appear at the drone's height. Assumes the ball is one solid colour
            and nothing else in view is that round.

Either way the ball's position comes from the pixel ray through its centre, intersected
with the plane the ball's centre sits on (ball_on_ground), so the drone's height and
attitude must be right.
"""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Blob:
    u: float          # centre, pixels
    v: float
    radius: float     # pixels
    area: float       # pixels
    contour: np.ndarray


class PinkDetector:
    """Pink blobs in a BGR image, biggest first.

    hue_range: [low, high] in OpenCV hue units (0-180, half degrees). low > high wraps
    through red, e.g. [170, 5].
    """

    def __init__(self, hue_range=(140, 175), min_saturation=80, min_value=60, min_area=30.0):
        low, high = (int(v) for v in hue_range)
        self.hues = [(low, high)] if low <= high else [(low, 180), (0, high)]
        self.min_saturation = int(min_saturation)
        self.min_value = int(min_value)
        self.min_area = float(min_area)
        self.open_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self.close_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))

    def mask(self, bgr):
        """Pink pixels as a 0/255 mask, minus speckle, small holes filled."""
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = None
        for low, high in self.hues:
            part = cv2.inRange(hsv, (low, self.min_saturation, self.min_value), (high, 255, 255))
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.open_kernel)
        return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.close_kernel)

    def detect(self, bgr):
        """Pink blobs of at least min_area pixels, biggest first -> ([Blob], mask)."""
        mask = self.mask(bgr)
        # [-2] works with both OpenCV 3 (3 return values) and 4 (2 return values)
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        blobs = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < self.min_area:
                continue
            m = cv2.moments(c)
            (_, _), r = cv2.minEnclosingCircle(c)
            blobs.append(Blob(m['m10'] / m['m00'], m['m01'] / m['m00'], float(r), float(area), c))
        blobs.sort(key=lambda b: b.area, reverse=True)
        return blobs, mask


class CircleDetector:
    """Round blobs of a given size in a grey image.

    The ball is one solid colour, so in grey it is a uniform disc, brighter or darker than
    the ground. The image is thresholded at many levels (cv2.SimpleBlobDetector) and blobs
    are kept if they are
        round       circularity 4 pi area / perimeter^2 >= min_circularity
                    (disc 1.0, square 0.785), convex, and not elongated;
        ball-sized  radius within [min_radius, max_radius] pixels.
    """

    def __init__(self, min_circularity=0.85):
        self.min_circularity = float(min_circularity)

    def detect(self, gray, min_radius, max_radius):
        """Round blobs with a radius in [min_radius, max_radius] pixels -> [Blob]."""
        p = cv2.SimpleBlobDetector_Params()
        p.minThreshold, p.maxThreshold, p.thresholdStep = 10, 250, 10
        p.minRepeatability = 2                    # must show up at 2+ threshold levels
        p.minDistBetweenBlobs = float(min_radius)
        p.filterByColor = False                   # brighter or darker than the ground
        p.filterByArea = True
        p.minArea, p.maxArea = float(np.pi * min_radius ** 2), float(np.pi * max_radius ** 2)
        p.filterByCircularity = True
        p.minCircularity = self.min_circularity
        p.filterByConvexity = True
        p.minConvexity = 0.9
        p.filterByInertia = True
        p.minInertiaRatio = 0.6                   # minor / major axis, squared-ish: no ellipses
        found = cv2.SimpleBlobDetector_create(p).detect(cv2.GaussianBlur(gray, (5, 5), 1.5))

        blobs = []
        for kp in found:
            u, v, r = kp.pt[0], kp.pt[1], kp.size / 2.0
            centre, axes = (int(round(u)), int(round(v))), (max(1, int(round(r))),) * 2
            outline = cv2.ellipse2Poly(centre, axes, 0, 0, 360, 10).reshape(-1, 1, 2)
            blobs.append(Blob(float(u), float(v), float(r), float(np.pi * r * r), outline))
        return blobs


def pixel_ray(u, v, K, D):
    """Undistorted ray through pixel (u, v) in the camera frame, scaled to z = 1."""
    pt = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), K, D).reshape(2)
    return np.array([pt[0], pt[1], 1.0])


def expected_radius_px(K, ball_radius, distance):
    """Apparent radius in pixels of a ball of ball_radius metres at distance metres."""
    return float(K[0, 0]) * ball_radius / max(distance, 1e-6)


def ball_on_ground(origin, direction, centre_height, max_range):
    """Intersect a ray (local frame, z up) with the plane z = centre_height.

    Returns the point, or None if the ray points up or level, or the hit is beyond max_range.
    """
    origin = np.asarray(origin, dtype=float)
    direction = np.asarray(direction, dtype=float)
    length = np.linalg.norm(direction)
    if length <= 0.0 or direction[2] > -0.05 * length:
        return None
    s = (centre_height - origin[2]) / direction[2]
    if s <= 0.0 or s * length > max_range:
        return None
    return origin + s * direction
