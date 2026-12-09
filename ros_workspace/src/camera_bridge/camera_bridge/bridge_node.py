"""
ROS 2 bridge for the child camera's UDP stream (child/pi/opossum_camera.py).

For every drone streaming to this port, publishes:
    /drone_<ID>/camera/image_raw             sensor_msgs/Image (decoded; only while subscribed)
    /drone_<ID>/camera/image_raw/compressed  sensor_msgs/CompressedImage (the JPEG as sent)
    /drone_<ID>/camera/camera_info           sensor_msgs/CameraInfo (when calibration_file is set)

Header stamps are the capture time on this machine's wall clock (see
stream_receiver.py), not the arrival time, so images line up with pose data.

Parameters:
    port              UDP port the drones send to (default 5600)
    bind_address      local address to listen on (default 0.0.0.0)
    topic_prefix      "{id}" becomes the drone ID (default /drone_{id}/camera)
    frame_id          "{id}" becomes the drone ID (default drone_{id}_camera)
    encoding          image_raw encoding: bgr8 or mono8 (default bgr8)
    calibration_file  calibration.json from ros_workspace/calibration
                      (keys K, dist, image_size); must match the stream resolution

Run:
    ros2 run camera_bridge camera_bridge
    ros2 run camera_bridge camera_bridge --ros-args -p encoding:=mono8 \
        -p calibration_file:=/path/to/calibration.json
"""
import array
import json
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from camera_bridge.stream_receiver import DEFAULT_PORT, RateStats, StreamReceiver, decode

# Reliable publishers match both reliable and best-effort subscribers.
QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                 history=HistoryPolicy.KEEP_LAST, depth=2)


def load_calibration(path):
    with open(path) as f:
        cal = json.load(f)
    K = [float(v) for row in cal['K'] for v in row]
    dist = [float(v) for v in cal['dist']]
    width, height = (int(v) for v in cal['image_size'])
    info = CameraInfo()
    info.width, info.height = width, height
    info.distortion_model = 'plumb_bob' if len(dist) <= 5 else 'rational_polynomial'
    info.d = dist
    info.k = K
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [K[0], K[1], K[2], 0.0,
              K[3], K[4], K[5], 0.0,
              K[6], K[7], K[8], 0.0]
    return info


class _DronePubs:
    def __init__(self, node, drone_id, prefix, frame_id):
        self.frame_id = frame_id
        self.raw = node.create_publisher(Image, f'{prefix}/image_raw', QOS)
        self.compressed = node.create_publisher(
            CompressedImage, f'{prefix}/image_raw/compressed', QOS)
        self.info = node.create_publisher(CameraInfo, f'{prefix}/camera_info', QOS)
        self.stats = RateStats(period=5.0)
        self.size_warned = False


class CameraBridge(Node):
    def __init__(self):
        super().__init__('camera_bridge')
        port = self.declare_parameter('port', DEFAULT_PORT).value
        bind = self.declare_parameter('bind_address', '0.0.0.0').value
        self.topic_prefix = self.declare_parameter('topic_prefix', '/drone_{id}/camera').value
        self.frame_id = self.declare_parameter('frame_id', 'drone_{id}_camera').value
        self.encoding = self.declare_parameter('encoding', 'bgr8').value
        cal_path = self.declare_parameter('calibration_file', '').value

        if self.encoding not in ('bgr8', 'mono8'):
            raise ValueError(f'encoding must be bgr8 or mono8, got {self.encoding!r}')
        self.calibration = load_calibration(cal_path) if cal_path else None

        self.rx = StreamReceiver(port, bind)
        self.drones = {}
        self.get_logger().info(
            f'listening on udp {bind}:{port} (receive buffer {self.rx.recv_buffer // 1024} KB)')
        if self.rx.recv_buffer < 1 << 20:
            self.get_logger().warn(
                'UDP receive buffer is under 1 MB; bursts may drop frames. '
                'On Linux: sudo sysctl -w net.core.rmem_max=8388608')

        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def destroy_node(self):
        self._running = False
        self._thread.join(timeout=2.0)
        self.rx.close()
        super().destroy_node()

    def _pubs(self, drone_id):
        pubs = self.drones.get(drone_id)
        if pubs is None:
            prefix = self.topic_prefix.format(id=drone_id)
            pubs = _DronePubs(self, drone_id, prefix, self.frame_id.format(id=drone_id))
            self.drones[drone_id] = pubs
            self.get_logger().info(f'drone {drone_id} streaming → {prefix}/image_raw')
        return pubs

    def _loop(self):
        while self._running and rclpy.ok():
            frame = self.rx.receive(timeout=0.5)
            if frame is not None:
                try:
                    self._publish(frame)
                except Exception as e:  # keep streaming whatever one frame does
                    self.get_logger().error(f'publish failed: {e}', throttle_duration_sec=5.0)

    def _publish(self, frame):
        pubs = self._pubs(frame.device_id)
        stamp = Time(nanoseconds=int(frame.stamp * 1e9)).to_msg()

        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.header.frame_id = pubs.frame_id
        msg.format = 'jpeg'
        msg.data = array.array('B', frame.jpeg)
        pubs.compressed.publish(msg)

        if pubs.raw.get_subscription_count() > 0:
            img = decode(frame, grayscale=(self.encoding == 'mono8'))
            if img is not None:
                raw = Image()
                raw.header.stamp = stamp
                raw.header.frame_id = pubs.frame_id
                raw.height, raw.width = img.shape[:2]
                raw.encoding = self.encoding
                raw.is_bigendian = 0
                raw.step = img.strides[0]
                raw.data = array.array('B', img.tobytes())
                pubs.raw.publish(raw)

        if self.calibration is not None:
            cal = self.calibration
            if (cal.width, cal.height) == (frame.width, frame.height):
                cal.header.stamp = stamp
                cal.header.frame_id = pubs.frame_id
                pubs.info.publish(cal)
            elif not pubs.size_warned:
                pubs.size_warned = True
                self.get_logger().error(
                    f'calibration is for {cal.width}x{cal.height} but drone {frame.device_id} '
                    f'streams {frame.width}x{frame.height}; not publishing camera_info. '
                    'Calibrate at the streaming resolution.')

        line = pubs.stats.add(frame)
        if line:
            self.get_logger().info(line)


def main(args=None):
    rclpy.init(args=args)
    node = CameraBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
