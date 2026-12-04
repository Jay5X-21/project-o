import os
import select
import sys
import termios
import threading
import time
import tty

import cv2
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage, Image

from lab6_capture.hold_teleop import read_key

HELP = """
Press SPACE (or c) to save a picture.
CTRL-C to quit
"""


def read_key(fd, timeout):
    rlist, _, _ = select.select([fd], [], [], timeout)
    if not rlist:
        return ''
    # read everything waiting so repeats don't pile up, and just use the last key
    data = os.read(fd, 1024).decode(errors='ignore')
    return data[-1] if data else ''


class CaptureImages(Node):

    def __init__(self):
        super().__init__('capture_images')

        self.declare_parameter('image_topic', '/image_raw')
        default_output_dir = os.path.abspath(os.path.join(
            os.path.dirname(__file__), '..', '..', '..', 'captures'))
        self.declare_parameter('output_dir', default_output_dir)
        self.declare_parameter('max_image_age', 1.0)

        self.image_topic = self.get_parameter('image_topic').value
        self.output_dir = self.get_parameter('output_dir').value
        self.max_image_age = self.get_parameter('max_image_age').value

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest_image = None
        self.latest_image_arrival = 0.0

        msg_type = CompressedImage
        self.create_subscription(msg_type, self.image_topic, self.on_image, 10)

        self.output_dir = os.path.join(
            self.output_dir,
            time.strftime('calib_%Y%m%d_%H%M%S'),
        )
        os.makedirs(self.output_dir, exist_ok=True)
        self.count = 0
        self.get_logger().info(
            f'listening on {self.image_topic}, saving images to {self.output_dir}')

    def on_image(self, msg):
        with self.lock:
            self.latest_image = msg
            self.latest_image_arrival = time.monotonic()

    def capture(self):
        with self.lock:
            msg = self.latest_image
            age = (time.monotonic() - self.latest_image_arrival
                   if self.latest_image is not None else 0.0)

        if msg is None:
            live = [name for name, types in self.get_topic_names_and_types()
                    if 'sensor_msgs/msg/Image' in types
                    and self.count_publishers(name) > 0]
            hint = (f'; image topics: {", ".join(live)}' if live
                    else '; no Image topics are currently publishing')
            self.get_logger().error(
                f'no images received on {self.image_topic}{hint}')
            return

        if age > self.max_image_age:
            self.get_logger().warn(
                f'last image is {age:.1f} s old, did the camera stop?')

        try:
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as ex:
            self.get_logger().error(
                f'couldn\'t convert the {msg.encoding} image: {ex}')
            return

        name = f'img_{self.count:04d}.png'
        path = os.path.join(self.output_dir, name)
        if not cv2.imwrite(path, frame):
            self.get_logger().error(f'couldn\'t save {path}')
            return

        self.count += 1
        self.get_logger().info(f'saved {name}')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CaptureImages()

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    print(HELP)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            key = read_key(fd, 0.1)
            if key in (' ', 'c', '\n'):
                node.capture()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)

    executor.shutdown()
    spin_thread.join(timeout=1.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
