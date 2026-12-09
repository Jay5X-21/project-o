#!/usr/bin/env python3
"""Vision for one drone's downward camera: ArUco markers and the pink ball.
Run one instance per drone.

Subscribes
    <image_topic>        sensor_msgs/Image, or CompressedImage if `compressed`
    <camera_info_topic>  sensor_msgs/CameraInfo (unless calibration_file is set)
    Drone pose, by pose_source:
      drone   /<drone>/position  geometry_msgs/Vector3  (N, E, Up)       the child firmware
              /<drone>/attitude  geometry_msgs/Vector3  (roll, pitch, yaw)
      mavros  <mavros_namespace>/local_position/pose  PoseStamped (ENU)  the parent

Publishes (all in the drone's local frame N, E, Up, frame_id "<drone>/local")
    /gcs/vision/<drone>/platform  PoseStamped  docking platform centre; the
                                  orientation is the platform's forward yaw
    /gcs/vision/<drone>/target    PoseStamped  task marker centre
    /gcs/vision/<drone>/ball      PoseStamped  ball centre (what the coordinator searches for)
    /gcs/vision/<drone>/debug     Image        annotated frame, turned so the drone's
                                               nose is at the top (optional)

Ball, by ball_detection (see ball.py):
    colour  the biggest pink blob (the parent's colour RealSense)
    shape   a round blob of the size the ball should appear at the drone's height (the
            child's greyscale camera; the ball is one solid colour, nothing else that round)
    yolo    a YOLO model trained on the ball seen from above (child's greyscale camera,
            tools/ball_yolo), most confident detection of a plausible size
Its position is where the camera ray through its centre meets the plane of the ball's
centre: ground_height is the ground's Up in the drone's local frame, so the drone's
height must be right.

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
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Vector3
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from opossum_gcs import aruco, ball
from opossum_gcs.geometry import CameraToLocal, camera_mount, rpy_from_enu, yaw_to_quaternion


# Images: only the newest one. When a frame takes longer to process than the camera's frame
# interval, a deeper queue would make every result (and the debug image) lag further behind.
LATEST = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)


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

        # Ball: 'colour' (biggest pink blob), 'shape' (ball-sized circle, grey is fine),
        # 'yolo' (trained model, grey is fine) or 'off'
        self.ball_detection = p('ball_detection', 'colour').value
        if self.ball_detection not in ('colour', 'shape', 'yolo', 'off'):
            raise ValueError(f"ball_detection must be colour, shape, yolo or off, got {self.ball_detection!r}")
        # colour: tune with tools/ball_test.py
        hue_range = p('ball_hue_range', [140, 175]).value          # OpenCV hue 0-180; low > high wraps through red
        min_saturation = p('ball_min_saturation', 80).value       # 0-255
        min_value = p('ball_min_value', 60).value                 # 0-255 (brightness)
        min_area = p('ball_min_area', 30.0).value                 # pink pixels
        # shape
        circularity = p('ball_circularity', 0.85).value           # 4 pi area / perimeter^2: disc 1, square 0.785
        self.size_tolerance = p('ball_size_tolerance', 1.5).value # circle radius within this factor of the ball's
        # yolo: ONNX model from tools/ball_yolo/train.py (relative paths: this package's config folder)
        ball_model = p('ball_model', 'ball_yolo_purple.onnx').value
        ball_confidence = p('ball_confidence', 0.4).value         # 0-1; raise if it sees balls that aren't there
        ball_model_size = p('ball_model_size', 0).value           # export size; 0 = read it from the model
        # both
        self.ball_radius = p('ball_diameter', 0.22).value / 2.0   # size 5 soccer ball
        self.ground_height = p('ground_height', 0.0).value        # Up of the ground in the drone's local frame
        self.max_range = p('ball_max_range', 8.0).value

        pose_source = p('pose_source', 'drone').value
        mavros = p('mavros_namespace', '/mavros').value.rstrip('/')

        self.debug = p('publish_debug_image', False).value

        self.detector = aruco.ArucoDetector(dictionary)
        self.pink_detector = ball.PinkDetector(hue_range, min_saturation, min_value, min_area)
        self.circle_detector = ball.CircleDetector(circularity)
        self.yolo_detector = None
        if self.ball_detection == 'yolo':
            if not os.path.isabs(ball_model):
                ball_model = os.path.join(get_package_share_directory('opossum_gcs'), 'config', ball_model)
            self.yolo_detector = ball.YoloDetector(ball_model, ball_confidence, ball_model_size or None)
            self.get_logger().info(f'Ball model {ball_model} ({self.yolo_detector.size} px input)')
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
        if pose_source == 'mavros':
            self.create_subscription(PoseStamped, f'{mavros}/local_position/pose', self.on_mavros_pose,
                                     qos_profile_sensor_data)
        elif pose_source == 'drone':
            self.create_subscription(Vector3, f'/{self.drone}/position', self.on_position,
                                     qos_profile_sensor_data)
            self.create_subscription(Vector3, f'/{self.drone}/attitude', self.on_attitude,
                                     qos_profile_sensor_data)
        else:
            raise ValueError(f"pose_source must be 'drone' or 'mavros', got {pose_source!r}")

        image_type = CompressedImage if compressed else Image
        self.create_subscription(image_type, image_topic, self.on_image, LATEST)

        self.platform_pub = self.create_publisher(PoseStamped, f'/gcs/vision/{self.drone}/platform', 10)
        self.target_pub = self.create_publisher(PoseStamped, f'/gcs/vision/{self.drone}/target', 10)
        self.ball_pub = self.create_publisher(PoseStamped, f'/gcs/vision/{self.drone}/ball', 10)
        self.debug_pub = self.create_publisher(Image, f'/gcs/vision/{self.drone}/debug', 1)

        self.get_logger().info(
            f'Vision for {self.drone} on {image_type.__name__} {image_topic}, pose from {pose_source}, '
            f'ball detection: {self.ball_detection}')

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

    def on_mavros_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.position = (p.y, p.x, p.z)                 # ENU -> N, E, Up
        self.rpy = rpy_from_enu(q.x, q.y, q.z, q.w)

    def decode(self, msg):
        """Image message -> BGR, or single channel if the camera streams grey."""
        if isinstance(msg, CompressedImage):
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_UNCHANGED)
            if img is not None and img.ndim == 3 and img.shape[2] == 4:
                img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
            return img
        if msg.encoding in ('mono8', '8UC1'):
            return self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        return self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    # ------------------------------------------------------------ processing

    def on_image(self, msg):
        if self.K is None or self.position is None or self.rpy is None:
            self.get_logger().warn('Waiting for intrinsics and drone pose',
                                   throttle_duration_sec=5.0)
            return

        img = self.decode(msg)
        if img is None:
            return
        gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        detections = self.detector.detect(gray)
        to_local = CameraToLocal(self.r_body_cam, self.t_body_cam, self.position, self.rpy)
        axes = []
        found = None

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

        if self.ball_detection != 'off':
            found = self.find_ball(img, gray, to_local)

        if self.debug:
            self.publish_debug(img, detections, axes, found, msg.header.stamp)

    def find_ball(self, img, gray, to_local):
        """Publish the ball if it is in view. Returns (candidates, pick) for the debug image:
        pick is (blob, local centre) or None."""
        camera = to_local.point((0.0, 0.0, 0.0))

        if self.ball_detection == 'colour':
            if img.ndim == 2:
                self.get_logger().warn("The camera streams grey: use ball_detection 'shape'",
                                       throttle_duration_sec=10.0)
                return None
            blobs, _ = self.pink_detector.detect(img)
            candidates = blobs[:1]      # the biggest pink blob is the ball

        else:
            # Only circles about the size the ball should be, from straight below (nearest)
            # to the farthest ground in view (an image corner).
            height = camera[2] - (self.ground_height + self.ball_radius)
            if height < 0.3:
                return None             # on the ground
            h, w = gray.shape[:2]
            farthest = height
            for u, v in ((0, 0), (w - 1, 0), (0, h - 1), (w - 1, h - 1)):
                ray = to_local.point(ball.pixel_ray(u, v, self.K, self.D)) - camera
                corner = ball.ball_on_ground(camera, ray, self.ground_height + self.ball_radius, self.max_range)
                farthest = self.max_range if corner is None else max(farthest, float(np.linalg.norm(corner - camera)))
            near = ball.expected_radius_px(self.K, self.ball_radius, height)
            far = ball.expected_radius_px(self.K, self.ball_radius, farthest)
            detector = self.yolo_detector if self.ball_detection == 'yolo' else self.circle_detector
            blobs = candidates = detector.detect(
                gray, far / self.size_tolerance, near * self.size_tolerance)

        for blob in candidates:
            ray = ball.pixel_ray(blob.u, blob.v, self.K, self.D)
            center = ball.ball_on_ground(camera, to_local.point(ray) - camera,
                                         self.ground_height + self.ball_radius, self.max_range)
            if center is None:
                continue
            distance = float(np.linalg.norm(center - camera))
            size = blob.radius / ball.expected_radius_px(self.K, self.ball_radius, distance)

            if self.ball_detection in ('shape', 'yolo') and not 1.0 / self.size_tolerance <= size <= self.size_tolerance:
                self.get_logger().info(f'circle at {distance:.1f} m is {size:.1f}x the size of the ball: ignored',
                                       throttle_duration_sec=2.0)
                continue

            self.publish(self.ball_pub, center, 0.0)
            self.get_logger().info(
                f'ball N={center[0]:.2f} E={center[1]:.2f} U={center[2]:.2f} '
                f'({distance:.2f} m away, {size:.2f}x the expected size)', throttle_duration_sec=1.0)
            return blobs, (blob, center)
        return blobs, None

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

    def publish_debug(self, frame, detections, axes, found=None, stamp=None):
        # Turn the image first and draw after, so the id labels stay upright.
        M, size = self.debug_rotation(frame.shape[1], frame.shape[0])
        img = cv2.warpAffine(frame, M, size)
        if img.ndim == 2:
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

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
        if found is not None:
            # Candidates (pink blobs / circles): thin orange outline; the ball: green circle
            blobs, pick = found
            for blob in blobs:
                outline = to_view(blob.contour.reshape(-1, 2)).astype(np.int32)
                cv2.polylines(img, [outline], True, (0, 165, 255), 1)
            if pick is not None:
                blob, center = pick
                u, v = to_view([blob.u, blob.v])[0]
                cv2.circle(img, (int(round(u)), int(round(v))), int(round(blob.radius)), (0, 255, 0), 2)
                cv2.putText(img, f'ball N{center[0]:.2f} E{center[1]:.2f}',
                            (int(round(u - blob.radius)), int(round(v - blob.radius - 6))),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
        out = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        if stamp is not None:
            out.header.stamp = stamp            # the frame's capture time: ros2 topic delay works on it
        self.debug_pub.publish(out)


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
