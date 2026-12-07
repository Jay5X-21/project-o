#!/usr/bin/env python3
"""Tune the parent's pink ball colour filter on the real ball, without ROS.

    python3 ros_workspace/tools/ball_test.py              # webcam 0
    python3 ros_workspace/tools/ball_test.py 1            # webcam 1
    python3 ros_workspace/tools/ball_test.py photo.jpg    # a still (e.g. a frame saved from the drone)

Starts from the parent_vision settings in gcs.yaml. Drag the sliders until the ball is
solid white in the mask and nothing else is, then press p to print the lines for
parent_vision in gcs.yaml. Click a pixel to print its HSV. q or Esc quits.
"""

import os
import sys

import cv2
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'opossum_gcs'))
from opossum_gcs import ball  # noqa: E402

CONFIG = os.path.join(HERE, '..', 'src', 'opossum_gcs', 'config', 'gcs.yaml')
SECTION = 'parent_vision'
WINDOW = 'ball_test'


def load_settings():
    with open(CONFIG) as f:
        p = yaml.safe_load(f)[SECTION]['ros__parameters']
    return dict(hue_low=p.get('ball_hue_range', [140, 175])[0],
                hue_high=p.get('ball_hue_range', [140, 175])[1],
                min_saturation=p.get('ball_min_saturation', 80),
                min_value=p.get('ball_min_value', 60),
                min_area=int(p.get('ball_min_area', 30.0)))


SLIDERS = [('hue_low', 180), ('hue_high', 180), ('min_saturation', 255), ('min_value', 255),
           ('min_area', 2000)]


def read_sliders():
    return {name: cv2.getTrackbarPos(name, WINDOW) for name, _ in SLIDERS}


def print_yaml(s):
    print(f'    ball_hue_range: [{s["hue_low"]}, {s["hue_high"]}]\n'
          f'    ball_min_saturation: {s["min_saturation"]}\n'
          f'    ball_min_value: {s["min_value"]}\n'
          f'    ball_min_area: {float(s["min_area"])}\n', flush=True)


def main():
    source = sys.argv[1] if len(sys.argv) > 1 else '0'
    still = None
    cap = None
    if source.isdigit():
        cap = cv2.VideoCapture(int(source))
        if not cap.isOpened():
            sys.exit(f'Could not open webcam {source}')
    else:
        still = cv2.imread(source, cv2.IMREAD_COLOR)
        if still is None:
            sys.exit(f'Could not read {source}')

    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    start = load_settings()
    for name, top in SLIDERS:
        cv2.createTrackbar(name, WINDOW, int(start[name]), top, lambda _: None)

    frame = {'img': None}

    def on_click(event, x, y, flags, param):
        img = frame['img']
        if event == cv2.EVENT_LBUTTONDOWN and img is not None:
            x %= img.shape[1]   # the window shows image | mask side by side
            h, s, v = cv2.cvtColor(img[y:y + 1, x:x + 1], cv2.COLOR_BGR2HSV)[0, 0]
            print(f'pixel ({x}, {y}): hue {h}  saturation {s}  value {v}', flush=True)
    cv2.setMouseCallback(WINDOW, on_click)

    s = start
    while True:
        if cap is not None:
            ok, img = cap.read()
            if not ok:
                break
        else:
            img = still.copy()
        frame['img'] = img

        s = read_sliders()
        detector = ball.PinkDetector((s['hue_low'], s['hue_high']), s['min_saturation'], s['min_value'],
                                     s['min_area'])
        blobs, mask = detector.detect(img)

        view = img.copy()
        for i, b in enumerate(blobs):
            colour = (0, 255, 0) if i == 0 else (0, 165, 255)   # green: the one taken as the ball
            cv2.circle(view, (int(b.u), int(b.v)), int(b.radius), colour, 2)
            cv2.putText(view, f'{b.area:.0f} px', (int(b.u - b.radius), int(b.v - b.radius - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)
        cv2.imshow(WINDOW, cv2.hconcat([view, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)]))

        key = cv2.waitKey(30) & 0xFF
        if key in (ord('q'), 27):
            break
        if key == ord('p'):
            print_yaml(s)

    print('Final settings:')
    print_yaml(s)
    if cap is not None:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
