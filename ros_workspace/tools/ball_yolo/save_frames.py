#!/usr/bin/env python3
"""
Save frames from the child's camera while it flies, for testing or training the ball model.

    python3 save_frames.py                         # /drone_1/camera/image_raw, 2 frames/s
    python3 save_frames.py --topic /drone_1/camera/image_raw --rate 5 --out real_frames/

Needs ROS sourced (same terminal setup as the vision node). Stop with Ctrl+C.
"""

import argparse
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--topic', default='/drone_1/camera/image_raw')
    ap.add_argument('--compressed', action='store_true', help='topic is sensor_msgs/CompressedImage')
    ap.add_argument('--rate', type=float, default=2.0, help='frames saved per second')
    ap.add_argument('--out', default='real_frames')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    rclpy.init()
    node = Node('save_frames')
    last = [0.0]
    count = [0]

    def on_image(msg):
        now = time.monotonic()
        if now - last[0] < 1.0 / args.rate:
            return
        last[0] = now
        if args.compressed:
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        else:
            channels = len(msg.data) // (msg.height * msg.width)
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, channels)
            img = img[:, :, 0] if channels == 1 else cv2.cvtColor(img[:, :, :3], cv2.COLOR_BGR2GRAY)
        if img is None:
            return
        path = os.path.join(args.out, f'frame_{int(time.time() * 1000)}.jpg')
        cv2.imwrite(path, img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        count[0] += 1
        if count[0] % 10 == 0:
            node.get_logger().info(f'{count[0]} frames saved in {args.out}')

    node.create_subscription(CompressedImage if args.compressed else Image, args.topic, on_image,
                             qos_profile_sensor_data)
    node.get_logger().info(f'saving {args.rate} frames/s from {args.topic} to {args.out}/')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
