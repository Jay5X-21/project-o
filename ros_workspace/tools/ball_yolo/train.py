#!/usr/bin/env python3
"""
Train the ball detector and export it for the vision node.

    pip install ultralytics                     # training only; the drone side doesn't need it
    python3 train.py ball_data/data.yaml        # -> ball_yolo.onnx (+ the run folder)

Starts from YOLO11n (small and fast, pretrained on COCO). Colour augmentation is off because
the camera is grey; brightness, scale, flips and mosaic stay on. Runs on a GPU if there is
one, Apple silicon (mps), or the CPU (slow: use fewer --epochs or Google Colab).

The exported ONNX model is what ball.YoloDetector loads with plain OpenCV (no ultralytics
or PyTorch on the ground station).
"""

import argparse
import os
import shutil


def pick_device():
    try:
        import torch
        if torch.cuda.is_available():
            return 0
        if getattr(torch.backends, 'mps', None) and torch.backends.mps.is_available():
            return 'mps'
    except ImportError:
        pass
    return 'cpu'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('data', help='data.yaml from make_dataset.py')
    ap.add_argument('--model', default='yolo11n.pt', help='starting weights (or a previous best.pt)')
    ap.add_argument('--epochs', type=int, default=60)
    ap.add_argument('--imgsz', type=int, default=640, help='matches the 640x480 camera')
    ap.add_argument('--batch', type=int, default=16)
    ap.add_argument('--device', default=None)
    ap.add_argument('--name', default='ball')
    ap.add_argument('--out', default='ball_yolo.onnx')
    args = ap.parse_args()

    from ultralytics import YOLO

    model = YOLO(args.model)
    model.train(
        data=args.data, epochs=args.epochs, imgsz=args.imgsz, batch=args.batch,
        device=args.device if args.device is not None else pick_device(),
        name=args.name, exist_ok=True, patience=20,
        hsv_h=0.0, hsv_s=0.0, hsv_v=0.4,          # grey camera: brightness only
        degrees=0.0, flipud=0.5, fliplr=0.5,      # flips only: rotating would inflate the boxes
        scale=0.2, translate=0.1, mosaic=1.0,
        single_cls=True,
    )
    best = os.path.join(model.trainer.save_dir, 'weights', 'best.pt')
    print(f'best weights: {best}')

    # opset 12 + fixed size: loads with OpenCV's DNN module, including Ubuntu 22.04's 4.5.4
    onnx = YOLO(best).export(format='onnx', imgsz=args.imgsz, opset=12, simplify=True, dynamic=False)
    shutil.copy(onnx, args.out)
    print(f'exported: {args.out}  (set ball_model to this file in gcs.yaml)')


if __name__ == '__main__':
    main()
