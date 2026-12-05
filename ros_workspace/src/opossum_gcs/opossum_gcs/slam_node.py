#!/usr/bin/env python3
"""Ground SLAM for the child's downward camera (see ground_slam.py).

Tracks the drone's position from ground features alone, with the parent's
platform tags as the only fixed reference. Every SlamParams field is also a
ROS parameter of the same name.

Subscribes
    <image_topic>        sensor_msgs/Image, or CompressedImage if `compressed`
    <camera_info_topic>  sensor_msgs/CameraInfo (unless calibration_file is set)
    /<drone>/position    geometry_msgs/Vector3 (N, E, Up): starts the map and checks its scale
    /<drone>/attitude    geometry_msgs/Vector3 (roll, pitch, yaw): gravity for the map's tilt

Publishes (local frame "<drone>/local": x = North, y = East, z = Up)
    /gcs/vision/<drone>/slam/pose   PoseStamped   drone (flight controller) position and
                                                  attitude (NED <- FRD quaternion); stamped
                                                  with the image's capture time
    /gcs/vision/<drone>/slam/path   nav_msgs/Path
    /gcs/vision/<drone>/slam/map    PointCloud2   landmarks, once a second
    /gcs/vision/<drone>/slam/state  String        waiting, tracking or lost
    /gcs/vision/<drone>/slam/debug  Image         features (grey), tracked (green), new (blue)
    /gcs/vision/<drone>/slam/mosaic Image         top-down ground picture stitched from the
                                                  keyframes, north up, once a second (mosaic.py)
    /gcs/<drone>/vision             PoseStamped   the pose again, rate-limited, for the drone's
                                                  firmware to forward to PX4 (forward_to_px4)
"""

import math
import os
import time
from dataclasses import fields

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Vector3
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2, PointField
from std_msgs.msg import String

from opossum_gcs import aruco
from opossum_gcs.geometry import CameraToLocal, camera_mount, rotation_to_quaternion
from opossum_gcs.ground_slam import GroundSlam, SlamParams
from opossum_gcs.mosaic import GroundMosaic

# Newest frame only: if a frame takes longer than the frame period, skip ahead.
LATEST = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)


class SlamNode(Node):

    def __init__(self):
        super().__init__('slam')

        p = self.declare_parameter
        self.drone = p('drone', 'drone_1').value
        image_topic = p('image_topic', f'/{self.drone}/camera/image_raw/compressed').value
        info_topic = p('camera_info_topic', f'/{self.drone}/camera/camera_info').value
        compressed = p('compressed', True).value
        calibration_file = p('calibration_file', '').value
        camera_yaw_deg = p('camera_yaw_deg', 0.0).value
        camera_offset = p('camera_offset', [0.0, 0.0, 0.0]).value
        dictionary = p('dictionary', 'DICT_4X4_50').value
        self.use_tags = p('use_tags', True).value
        platform_ids = p('platform_marker_ids', [0, 1, 2, 3]).value
        platform_offset = p('platform_marker_offset', 0.06).value
        platform_rotations = p('platform_marker_rotations_deg', [0.0, 0.0, 0.0, 0.0]).value
        self.platform_size = p('platform_marker_size', 0.03048).value
        self.prior_timeout = p('prior_timeout', 0.5).value
        self.debug = p('publish_debug_image', False).value
        self.forward = p('forward_to_px4', False).value
        self.forward_period = 1.0 / p('px4_rate_hz', 20.0).value
        self.publish_mosaic_image = p('publish_mosaic', True).value
        self.mosaic_resolution = p('mosaic_resolution', 0.005).value
        self.mosaic_max_px = p('mosaic_max_px', 4000).value
        self.mosaic_publish_max_px = p('mosaic_publish_max_px', 1500).value
        self.mosaic_file = os.path.expanduser(p('mosaic_file', '').value)

        defaults = SlamParams()
        self.params = SlamParams(**{f.name: p(f.name, getattr(defaults, f.name)).value
                                    for f in fields(SlamParams)})

        self.detector = aruco.ArucoDetector(dictionary)
        self.layout = aruco.platform_layout(platform_ids, platform_offset, platform_rotations)
        self.r_body_cam, self.t_body_cam = camera_mount(camera_yaw_deg, camera_offset)
        self.frame_id = f'{self.drone}/local'
        self.bridge = CvBridge()

        self.slam = None
        if calibration_file:
            if not os.path.isabs(calibration_file):
                calibration_file = os.path.join(
                    get_package_share_directory('opossum_gcs'), 'config', calibration_file)
            K, D = aruco.load_calibration(calibration_file)
            self.slam = GroundSlam(K, D, self.params)
            self.get_logger().info(f'Loaded intrinsics from {calibration_file}')
        else:
            self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data)

        self.position = self.rpy = None
        self.position_time = self.rpy_time = -1e9
        self.create_subscription(Vector3, f'/{self.drone}/position', self.on_position,
                                 qos_profile_sensor_data)
        self.create_subscription(Vector3, f'/{self.drone}/attitude', self.on_attitude,
                                 qos_profile_sensor_data)
        image_type = CompressedImage if compressed else Image
        self.create_subscription(image_type, image_topic, self.on_image, LATEST)

        base = f'/gcs/vision/{self.drone}/slam'
        self.pose_pub = self.create_publisher(PoseStamped, f'{base}/pose', 10)
        self.path_pub = self.create_publisher(Path, f'{base}/path', 1)
        self.map_pub = self.create_publisher(PointCloud2, f'{base}/map', 1)
        self.state_pub = self.create_publisher(String, f'{base}/state', 10)
        self.debug_pub = self.create_publisher(Image, f'{base}/debug', 1)
        self.px4_pub = self.create_publisher(PoseStamped, f'/gcs/{self.drone}/vision', 10)
        self.mosaic_pub = self.create_publisher(Image, f'{base}/mosaic', 1)
        self.create_timer(1.0, self.publish_map)
        self.create_timer(1.0, self.publish_mosaic)

        self.path = Path()
        self.path.header.frame_id = self.frame_id
        self.last_forward_slot = None
        self.last_state = None
        self.proc_ms = 0.0
        self.mosaic = None
        self.here = None                # (N, E, yaw) of the last pose, for the mosaic
        self.saved_frames = 0
        self.saved_time = time.monotonic()

        self.get_logger().info(
            f'SLAM for {self.drone} on {image_type.__name__} {image_topic}; '
            f'forwarding to PX4: {"on" if self.forward else "off"}')

    # ---------------------------------------------------------------- inputs

    def on_info(self, msg):
        if self.slam is None:
            K = np.array(msg.k, dtype=float).reshape(3, 3)
            D = np.array(msg.d, dtype=float)
            self.slam = GroundSlam(K, D, self.params)
            self.get_logger().info('Got camera intrinsics from camera_info')

    def on_position(self, msg):
        self.position = (msg.x, msg.y, msg.z)
        self.position_time = time.monotonic()

    def on_attitude(self, msg):
        self.rpy = (msg.x, msg.y, msg.z)
        self.rpy_time = time.monotonic()

    def prior(self):
        """Camera pose from the flight controller, or None if its telemetry is stale."""
        now = time.monotonic()
        if (self.position is None or self.rpy is None
                or now - self.position_time > self.prior_timeout
                or now - self.rpy_time > self.prior_timeout):
            return None
        tf = CameraToLocal(self.r_body_cam, self.t_body_cam, self.position, self.rpy)
        return tf.r_ned_cam, tf.t_ned_cam

    def decode(self, msg):
        if isinstance(msg, CompressedImage):
            return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        return self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')

    # ------------------------------------------------------------ processing

    def on_image(self, msg):
        if self.slam is None:
            self.get_logger().warn('Waiting for camera intrinsics', throttle_duration_sec=5.0)
            return
        gray = self.decode(msg)
        if gray is None:
            return
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()
        t = stamp.sec + stamp.nanosec * 1e-9

        tags = None
        if self.use_tags:
            pts = aruco.platform_points(self.detector.detect(gray), self.layout, self.platform_size)
            if pts is not None:
                tags = pts[:2]

        prior = self.prior()
        t0 = time.perf_counter()
        res = self.slam.process(gray, t, prior=prior, tags=tags)
        self.proc_ms = 0.9 * self.proc_ms + 0.1 * 1000.0 * (time.perf_counter() - t0)

        if res.state != self.last_state:
            self.state_pub.publish(String(data=res.state))
            self.get_logger().info(f'SLAM {res.state}')
            self.last_state = res.state
        if res.state == 'waiting':
            why = 'no flight controller telemetry' if prior is None else 'too low, too tilted or too few features'
            self.get_logger().info(f'Waiting to start the map: {why}', throttle_duration_sec=2.0)
        if res.loop_closed:
            self.get_logger().info(f'Loop closed on the {res.loop_closed}: moved {100 * res.correction:.1f} cm')

        if res.ok:
            self.publish_pose(stamp, res)
            if res.keyframe and (self.publish_mosaic_image or self.mosaic_file):
                if self.mosaic is None:
                    self.mosaic = GroundMosaic(self.slam.K, self.slam.D, self.mosaic_resolution,
                                               self.mosaic_max_px)
                self.mosaic.add(gray, res.R_wc, res.c)
        if self.debug:
            self.publish_debug(gray, res, tags)

    def publish_pose(self, stamp, res):
        R_wb = res.R_wc @ self.r_body_cam.T
        p = res.c - R_wb @ self.t_body_cam           # flight controller, NED

        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(p[0]), float(p[1]), float(-p[2])
        q = rotation_to_quaternion(R_wb)
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q
        self.pose_pub.publish(msg)
        self.here = (float(p[0]), float(p[1]), math.atan2(R_wb[1, 0], R_wb[0, 0]))

        self.path.header.stamp = stamp
        self.path.poses.append(msg)
        del self.path.poses[:-3000]
        if len(self.path.poses) % 5 == 0:
            self.path_pub.publish(self.path)

        # One pose per 1/px4_rate_hz slot: 25 fps in, ~20 Hz out.
        slot = int((stamp.sec + stamp.nanosec * 1e-9) / self.forward_period)
        if self.forward and slot != self.last_forward_slot:
            self.px4_pub.publish(msg)
            self.last_forward_slot = slot

        self.get_logger().info(
            f'N={p[0]:.2f} E={p[1]:.2f} U={-p[2]:.2f} inliers={res.inliers} '
            f'map={res.landmarks} tags={"yes" if res.tags_used else "no"} {self.proc_ms:.0f} ms',
            throttle_duration_sec=1.0)

    def publish_map(self):
        if self.slam is None or not len(self.slam.pts):
            return
        pts = self.slam.landmarks_ned().astype(np.float32)
        pts[:, 2] *= -1.0                             # NED -> N, E, Up
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.is_bigendian = False
        msg.point_step, msg.row_step = 12, 12 * len(pts)
        msg.is_dense = True
        msg.data = pts.tobytes()
        self.map_pub.publish(msg)

    def publish_mosaic(self):
        if self.mosaic is None:
            return
        if self.publish_mosaic_image:
            trail = [(ps.pose.position.x, ps.pose.position.y) for ps in self.path.poses]
            img = self.mosaic.render(trail, self.here, self.mosaic_publish_max_px)
            msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            self.mosaic_pub.publish(msg)
        if self.mosaic_file and time.monotonic() - self.saved_time > 10.0:
            self.save_mosaic()

    def save_mosaic(self):
        """Write the mosaic to mosaic_file if it has changed since the last save."""
        self.saved_time = time.monotonic()
        if not self.mosaic_file or self.mosaic is None or self.mosaic.frames == self.saved_frames:
            return
        if self.mosaic.save(self.mosaic_file):
            self.saved_frames = self.mosaic.frames
            self.get_logger().info(f'Saved the mosaic to {self.mosaic_file}: {self.mosaic.describe()}')
        else:
            self.get_logger().warn(f'Could not write the mosaic to {self.mosaic_file}')

    def publish_debug(self, gray, res, tags):
        img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for u, v in res.features.astype(int):
            cv2.circle(img, (int(u), int(v)), 1, (160, 160, 160), -1)
        for u, v in res.inlier_uv.astype(int):
            cv2.circle(img, (int(u), int(v)), 3, (0, 220, 0), 1)
        for u, v in res.new_uv.astype(int):
            cv2.circle(img, (int(u), int(v)), 2, (255, 120, 0), -1)
        if tags is not None:
            for quad in tags[1].reshape(-1, 4, 2).astype(np.int32):
                cv2.polylines(img, [quad], True, (0, 200, 255) if res.tags_used else (0, 0, 255), 1)
        text = f'{res.state}  inliers {res.inliers}/{res.matches}  map {res.landmarks}'
        if res.ok:
            text += f'  h {-res.c[2]:.2f} m'
        cv2.putText(img, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(img, encoding='bgr8'))


def main():
    rclpy.init()
    node = SlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_mosaic()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
