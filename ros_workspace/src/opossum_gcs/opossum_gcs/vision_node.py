#!/usr/bin/env python3
"""ArUco vision for one drone's downward camera. Run one instance per drone.

Subscribes
    <image_topic>        sensor_msgs/Image, or CompressedImage if `compressed`
    <camera_info_topic>  sensor_msgs/CameraInfo (unless calibration_file is set)
    /<drone>/position    geometry_msgs/Vector3  (N, E, Up)
    /<drone>/attitude    geometry_msgs/Vector3  (roll, pitch, yaw)

Publishes (all in the drone's local frame, frame_id "<drone>/local")
    /gcs/vision/<drone>/platform  PoseStamped  docking platform centre; the
                                  orientation is the platform's forward yaw
    /gcs/vision/<drone>/target    PoseStamped  task marker centre
    /gcs/vision/<drone>/debug     Image        annotated frame, turned so the drone's
                                               nose is at the top (optional)

Stamps use the GCS clock at receive time: the companion computers' clocks
(the Pi Zero has no RTC) are not assumed to be synced.
"""

import math
import os

import numpy as np
import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Vector3
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from opossum_gcs import aruco
from opossum_gcs.geometry import CameraToLocal, camera_mount, yaw_to_quaternion


class VisionNode(Node):

    def __init__(self):
        super().__init__('vision')

        p = self.declare_parameter
        self.drone = p('drone', 'drone_2').value
        image_topic = p('image_topic', f'/{self.drone}/camera/image_raw/compressed').value
        info_topic = p('camera_info_topic', f'/{self.drone}/camera/camera_info').value
        compressed = p('compressed', True).value
        calibration_file = p('calibration_file', '').value
        camera_yaw_deg = p('camera_yaw_deg', 0.0).value
        self.camera_yaw_deg = camera_yaw_deg
        camera_offset = p('camera_offset', [0.0, 0.0, 0.0]).value
        dictionary = p('dictionary', 'DICT_4X4_50').value

        self.detect_platform = p('detect_platform', False).value
        platform_ids = p('platform_marker_ids', [0, 1, 2, 3]).value
        platform_offset = p('platform_marker_offset', 0.06).value
        platform_rotations = p('platform_marker_rotations_deg', [0.0, 0.0, 0.0, 0.0]).value
        platform_size = p('platform_marker_size', 0.03048).value
        # The two larger markers left of the plus, [front, back]
        side_ids = p('platform_med_marker_ids', [14, 15]).value
        side_offset = p('platform_med_marker_offset', [0.099, 0.09275]).value
        side_size = p('platform_med_marker_size', 0.0495).value
        side_rotations = p('platform_med_marker_rotations_deg', [0.0, 0.0]).value

        self.target_id = p('target_marker_id', 10).value
        self.target_size = p('target_marker_size', 0.05).value

        self.debug = p('publish_debug_image', False).value

        self.detector = aruco.ArucoDetector(dictionary)
        self.layout = aruco.add_side_markers(
            aruco.platform_layout(platform_ids, platform_offset, platform_size, platform_rotations),
            side_ids, side_offset, side_size, side_rotations)
        if self.detect_platform:
            self.get_logger().info('Platform markers: ' + ', '.join(
                f'{i} ({size * 1000:.1f} mm at x={x:+.3f} y={y:+.3f})'
                for i, ((x, y), _, size) in self.layout.items()))
        self.r_body_cam, self.t_body_cam = camera_mount(camera_yaw_deg, camera_offset)
        self.frame_id = f'{self.drone}/local'
        self.bridge = CvBridge()

        self.K = self.D = None
        if calibration_file:
            # relative paths are relative to this package's config/ (next to gcs.yaml)
            if not os.path.isabs(calibration_file):
                calibration_file = os.path.join(
                    get_package_share_directory('opossum_gcs'), 'config', calibration_file)
            self.K, self.D = aruco.load_calibration(calibration_file)
            self.get_logger().info(f'Loaded intrinsics from {calibration_file}')
        else:
            self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data)

        self.position = None
        self.rpy = None
        self.create_subscription(Vector3, f'/{self.drone}/position', self.on_position,
                                 qos_profile_sensor_data)
        self.create_subscription(Vector3, f'/{self.drone}/attitude', self.on_attitude,
                                 qos_profile_sensor_data)

        image_type = CompressedImage if compressed else Image
        self.create_subscription(image_type, image_topic, self.on_image, qos_profile_sensor_data)

        self.platform_pub = self.create_publisher(PoseStamped, f'/gcs/vision/{self.drone}/platform', 10)
        self.target_pub = self.create_publisher(PoseStamped, f'/gcs/vision/{self.drone}/target', 10)
        self.debug_pub = self.create_publisher(Image, f'/gcs/vision/{self.drone}/debug', 1)

        self.get_logger().info(f'Vision for {self.drone} on {image_type.__name__} {image_topic}')

    # ---------------------------------------------------------------- inputs

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)
            self.D = np.array(msg.d, dtype=float)
            self.get_logger().info('Got camera intrinsics from camera_info')

    def on_position(self, msg):
        self.position = (msg.x, msg.y, msg.z)

    def on_attitude(self, msg):
        self.rpy = (msg.x, msg.y, msg.z)

    def decode(self, msg):
        if isinstance(msg, CompressedImage):
            return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        return self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')

    # ------------------------------------------------------------ processing

    def on_image(self, msg):
        if self.K is None or self.position is None or self.rpy is None:
            self.get_logger().warn('Waiting for intrinsics and drone pose',
                                   throttle_duration_sec=5.0)
            return

        gray = self.decode(msg)
        if gray is None:
            return

        detections = self.detector.detect(gray)
        to_local = CameraToLocal(self.r_body_cam, self.t_body_cam, self.position, self.rpy)
        axes = []

        if self.detect_platform:
            result = aruco.solve_platform(detections, self.layout, self.K, self.D)
            if result is not None:
                R, t, used, _ = result
                center = to_local.point(t)
                forward_yaw = to_local.heading(R[:, 1])  # platform +y = nose
                self.publish(self.platform_pub, center, forward_yaw)
                axes.append((R, t, 0.05))
                # Relative to the drone, ignoring tilt: a platform moved toward
                # the nose must show fwd increasing, else fix camera_yaw_deg.
                fwd, right, down = self.r_body_cam @ t + self.t_body_cam
                self.get_logger().info(
                    f'platform N={center[0]:.2f} E={center[1]:.2f} U={center[2]:.2f} '
                    f'(from drone fwd={fwd:+.2f} right={right:+.2f} down={down:.2f}) '
                    f'markers={used}', throttle_duration_sec=1.0)

        if self.target_id in detections:
            result = aruco.solve_marker(detections[self.target_id], self.target_size, self.K, self.D)
            if result is not None:
                R, t = result
                center = to_local.point(t)
                self.publish(self.target_pub, center, 0.0)
                axes.append((R, t, self.target_size))
                self.get_logger().info(
                    f'target N={center[0]:.2f} E={center[1]:.2f} U={center[2]:.2f} '
                    f'range={t[2]:.2f}m', throttle_duration_sec=1.0)

        if self.debug:
            self.publish_debug(gray, detections, axes)

    def publish(self, pub, center, yaw):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in center)
        q = yaw_to_quaternion(yaw)
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q
        pub.publish(msg)

    def debug_rotation(self, width, height):
        """2x3 pixel map and output size that turn the camera image so the
        drone's nose is at the top, undoing camera_yaw_deg."""
        a = math.radians(self.camera_yaw_deg)
        c, s = abs(math.cos(a)), abs(math.sin(a))
        size = (int(round(width * c + height * s)), int(round(width * s + height * c)))
        # OpenCV angles are counter-clockwise; the camera is turned clockwise
        M = cv2.getRotationMatrix2D(((width - 1) / 2.0, (height - 1) / 2.0),
                                    -self.camera_yaw_deg, 1.0)
        M[0, 2] += (size[0] - width) / 2.0
        M[1, 2] += (size[1] - height) / 2.0
        return M, size

    def publish_debug(self, gray, detections, axes):
        # Turn the image first and draw after, so the id labels stay upright.
        M, size = self.debug_rotation(gray.shape[1], gray.shape[0])
        img = cv2.cvtColor(cv2.warpAffine(gray, M, size), cv2.COLOR_GRAY2BGR)

        def to_view(px):
            return np.asarray(px, dtype=np.float64).reshape(-1, 2) @ M[:, :2].T + M[:, 2]

        if detections:
            ids = np.array(list(detections.keys()), dtype=np.int32).reshape(-1, 1)
            corners = [to_view(c).reshape(1, 4, 2).astype(np.float32) for c in detections.values()]
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
        for R, t, length in axes:
            # cv2.drawFrameAxes only draws into the unrotated image: project and draw here
            obj = np.array([[0, 0, 0], [length, 0, 0], [0, length, 0], [0, 0, length]], dtype=np.float64)
            px, _ = cv2.projectPoints(obj, cv2.Rodrigues(R)[0], t, self.K, self.D)
            view = to_view(px)
            # Up close an axis tip can sit beside or behind the lens. The
            # distortion model then sends it towards infinity (cv2.line rejects
            # it) or somewhere meaningless: draw only points within ~56 degrees
            # of the optical axis, and clamp to a range cv2.line accepts.
            cam = obj @ R.T + t
            drawable = ((cam[:, 2] > 1e-6)
                        & (np.hypot(cam[:, 0], cam[:, 1]) < 1.5 * cam[:, 2])
                        & np.isfinite(view).all(axis=1))
            if not drawable[0]:
                continue
            o, x, y, z = (tuple(int(round(v)) for v in p) for p in np.clip(view, -10000, 10000))
            for end, ok, colour in ((x, drawable[1], (0, 0, 255)),
                                    (y, drawable[2], (0, 255, 0)),
                                    (z, drawable[3], (255, 0, 0))):
                if ok:
                    cv2.line(img, o, end, colour, 3)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(img, encoding='bgr8'))


def main():
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
