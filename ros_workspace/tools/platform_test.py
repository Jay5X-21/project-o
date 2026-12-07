#!/usr/bin/env python3

import math
import os
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'opossum_gcs'))
from opossum_gcs import aruco  # noqa: E402

# Settings
CAMERA = 0                # webcam index for cv2.VideoCapture
CONFIG = os.path.join(HERE, '..', 'src', 'opossum_gcs', 'config', 'gcs.yaml')
SECTION = 'child_vision'  # node section of the config to read the platform layout from
CALIBRATION = ''          # calibration.json from tools/calibration; '' = guess from HFOV
HFOV_DEG = 60.0           # horizontal field of view guess, used when CALIBRATION is ''

def load_settings(path, section):
    with open(path) as f:
        p = yaml.safe_load(f)[section]['ros__parameters']
    return dict(
        dictionary=p.get('dictionary', 'DICT_4X4_50'),
        ids=p.get('platform_marker_ids', [2, 3, 5,6]),
        size=p.get('platform_marker_size', 0.03048),
        offset=p.get('platform_marker_offset', 0.06),
        rotations=p.get('platform_marker_rotations_deg', [0.0, 0.0, 0.0, 0.0]),
        side_ids=p.get('platform_med_marker_ids', [14, 15]),
        side_offset=p.get('platform_med_marker_offset', [0.099, 0.09275]),
        side_size=p.get('platform_med_marker_size', 0.0495),
        side_rotations=p.get('platform_med_marker_rotations_deg', [0.0, 0.0]),
    )


def intrinsics(width, height):
    if CALIBRATION:
        return aruco.load_calibration(CALIBRATION)
    # Rough pinhole guess from the field of view: good enough to see whether
    # the centre lands in the right place, not for accurate distances.
    f = (width / 2.0) / math.tan(math.radians(HFOV_DEG) / 2.0)
    K = np.array([[f, 0, width / 2.0], [0, f, height / 2.0], [0, 0, 1]])
    return K, np.zeros(5)


def main():
    s = load_settings(CONFIG, SECTION)
    layout = aruco.add_side_markers(
        aruco.platform_layout(s['ids'], s['offset'], s['size'], s['rotations']),
        s['side_ids'], s['side_offset'], s['side_size'], s['side_rotations'])
    detector = aruco.ArucoDetector(s['dictionary'])
    print(f'Layout from {os.path.relpath(CONFIG)} [{SECTION}]:')
    names = ['front', 'right', 'back', 'left', 'side front', 'side back']
    for name, i in zip(names, list(s['ids']) + list(s['side_ids'])):
        (x, y), r, size = layout[i]
        print(f'  {name:10s} id {i}: x={x:+.3f} y={y:+.3f} rot={r:.0f} deg size={size * 1000:.1f} mm')

    cap = cv2.VideoCapture(CAMERA)
    K = D = None

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if K is None:
            K, D = intrinsics(frame.shape[1], frame.shape[0])

        detections = detector.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))

        # Tag outlines: green = platform marker, grey = any other tag.
        for i, c in detections.items():
            cv2.polylines(frame, [c.astype(np.int32)], True,
                          (0, 255, 0) if i in layout else (128, 128, 128), 2)

        # Estimated platform centre.
        result = aruco.solve_platform(detections, layout, K, D, max_reproj_m=float('inf'))
        if result is not None:
            R, t, _, _ = result
            center_px = cv2.projectPoints(np.zeros((1, 3)), cv2.Rodrigues(R)[0], t, K, D)[0].reshape(2)
            cv2.circle(frame, tuple(center_px.astype(int)), 6, (0, 0, 255), -1)

        cv2.imshow('platform test', frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
