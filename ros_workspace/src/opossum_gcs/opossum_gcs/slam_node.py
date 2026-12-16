#!/usr/bin/env python3
"""Ground SLAM for the child's downward camera (ground_slam.py), run the way the parent's
parent_slam runs: one map, one mosaic and one debug log per flight.

    ros2 launch opossum_gcs vision.launch.py        (as child_slam)

A flight lasts from the child leaving `disarmed` (the firmware's `armed`, then `mission`,
`returning_home`, `landing`: flying_states) until it is `disarmed` or `killed` again
(/<drone>/state). Each flight starts a new map, and writes new files named after its start:
    <mosaic_dir>/mosaic_<time>.png        the ground stitched from the keyframes, north up
    <mosaic_dir>/mosaic_<time>_track.jpg  the same with the flight path
    <mosaic_dir>/mosaic_<time>.json       metres per pixel, local N / E of the corner
    <log_dir>/flight_<time>/              debug log (flight_log.py): every frame as the SLAM
                                          saw it, with its prior, tags and result. Replay it
                                          on a laptop: ros2 run opossum_gcs slam_replay <folder>
While flying the mosaic is rewritten every autosave_period, and Ctrl-C saves too, so a
crash loses little. require_armed: false maps all the time (each flight end still starts
new files): for the bench, with no firmware connected.

The SLAM tracks the drone from ground features alone, with the parent's platform tags as
the only fixed reference (SLAM_README.md). Every SlamParams field is also a ROS parameter.

Subscribes
    <image_topic>        sensor_msgs/CompressedImage (Image if not `compressed`)
    <camera_info_topic>  sensor_msgs/CameraInfo (unless calibration_file is set)
    /<drone>/position    geometry_msgs/Vector3 (N, E, Up): starts the map and checks its scale
    /<drone>/attitude    geometry_msgs/Vector3 (roll, pitch, yaw): gravity for the map's tilt
    /<drone>/state       std_msgs/String: disarmed, armed, mission, ... (the flights)

Publishes (local frame "<drone>/local": x = North, y = East, z = Up)
    /gcs/vision/<drone>/slam/pose   PoseStamped   drone (flight controller) position and
                                                  attitude (NED <- FRD quaternion), stamped
                                                  with the image's capture time
    /gcs/vision/<drone>/slam/path   nav_msgs/Path
    /gcs/vision/<drone>/slam/map    PointCloud2   landmarks, once a second
    /gcs/vision/<drone>/slam/state  String        idle, waiting, tracking or lost
    /gcs/vision/<drone>/slam/saved  String        the mosaic written at each flight's end
    /gcs/vision/<drone>/slam/debug  Image         features (grey), tracked (green), new (blue),
                                                  tags; if publish_debug_image
    /gcs/vision/<drone>/slam/mosaic Image         this flight's mosaic, north up, once a
                                                  second while something watches it
    /gcs/<drone>/vision             PoseStamped   the pose again, rate-limited, for the drone's
                                                  firmware to forward to PX4 (forward_to_px4)
"""

import math
import os
import signal
import socket
import sys
import time
from dataclasses import asdict, fields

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
from opossum_gcs.flight_log import FlightLog, as_list, git_commit
from opossum_gcs.geometry import CameraToLocal, camera_mount, rotation_to_quaternion
from opossum_gcs.ground_slam import GroundSlam, SlamParams
from opossum_gcs.mosaic import GroundMosaic
from opossum_gcs.slam_files import MosaicWriter, flight_name, log_name

# Newest frame only: if a frame takes longer than the frame period, skip ahead.
LATEST = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)

# The child firmware's states (child/firmware/main/main.c) in which it may be flying.
FLYING_STATES = ['armed', 'mission', 'returning_home', 'landing']


class SlamNode(Node):

    def __init__(self):
        super().__init__('slam')
        self.param_values = {}

        def p(name, default):
            value = self.declare_parameter(name, default).value
            self.param_values[name] = value
            return value

        self.drone = p('drone', 'drone_1')
        image_topic = p('image_topic', f'/{self.drone}/camera/image_raw/compressed')
        info_topic = p('camera_info_topic', f'/{self.drone}/camera/camera_info')
        compressed = p('compressed', True)
        calibration_file = p('calibration_file', '')
        camera_yaw_deg = p('camera_yaw_deg', 0.0)
        camera_offset = p('camera_offset', [0.0, 0.0, 0.0])
        dictionary = p('dictionary', 'DICT_4X4_50')
        self.use_tags = p('use_tags', True)
        # With the parent's MAVROS state topic here (e.g. /state), the platform tags are used only
        # while the parent is disarmed: tags seen on a parent carrying the child in the air would
        # pin the map at the wrong height (ground_slam assumes the platform sits platform_height
        # above the ground). '' = always use them.
        parent_state_topic = p('parent_state_topic', '')
        self.parent_armed = None        # None until the parent's state arrives
        self.parent_state_time = None
        self.tags_allowed = None
        platform_ids = p('platform_marker_ids', [0, 1, 2, 3])
        platform_offset = p('platform_marker_offset', 0.06)
        platform_rotations = p('platform_marker_rotations_deg', [0.0, 0.0, 0.0, 0.0])
        platform_size = p('platform_marker_size', 0.03048)
        self.prior_timeout = p('prior_timeout', 0.5)
        self.debug = p('publish_debug_image', False)
        self.forward = p('forward_to_px4', False)
        self.forward_period = 1.0 / p('px4_rate_hz', 20.0)

        # Flights, mosaics and logs: as parent_slam.
        self.require_armed = p('require_armed', True)
        self.flying_states = [s.strip().lower() for s in p('flying_states', FLYING_STATES)]
        self.mosaic_dir = os.path.expanduser(p('mosaic_dir', f'~/opossum_mosaics/{self.drone}'))
        self.mosaic_resolution = p('mosaic_resolution', 0.005)
        self.mosaic_max_px = p('mosaic_max_px', 4000)
        self.mosaic_min_height = p('mosaic_min_height', 0.3)
        self.autosave_period = p('autosave_period', 30.0)
        self.publish_mosaic_image = p('publish_mosaic', True)
        self.mosaic_publish_period = p('mosaic_publish_period', 1.0)
        self.mosaic_publish_max_px = p('mosaic_publish_max_px', 1500)
        self.log_dir = os.path.expanduser(p('log_dir', f'~/opossum_logs/{self.drone}'))
        self.log_images = p('log_images', True)
        self.log_max_mb = p('log_max_mb', 3000.0)

        defaults = SlamParams()
        self.params = SlamParams(**{f.name: p(f.name, getattr(defaults, f.name)) for f in fields(SlamParams)})

        self.detector = aruco.ArucoDetector(dictionary)
        self.layout = aruco.platform_layout(platform_ids, platform_offset, platform_size, platform_rotations)
        self.r_body_cam, self.t_body_cam = camera_mount(camera_yaw_deg, camera_offset)
        self.frame_id = f'{self.drone}/local'
        self.bridge = CvBridge()
        self.topics = {'image': image_topic, 'camera_info': info_topic, 'compressed': compressed,
                       'position': f'/{self.drone}/position', 'attitude': f'/{self.drone}/attitude',
                       'state': f'/{self.drone}/state'}

        self.K = self.D = None
        self.calibration = None
        if calibration_file:
            if not os.path.isabs(calibration_file):
                calibration_file = os.path.join(
                    get_package_share_directory('opossum_gcs'), 'config', calibration_file)
            self.K, self.D = aruco.load_calibration(calibration_file)
            self.calibration = calibration_file
            self.get_logger().info(f'Loaded intrinsics from {calibration_file}')
        else:
            self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data)

        self.position = self.rpy = None
        self.position_time = self.rpy_time = -1e9
        self.create_subscription(Vector3, self.topics['position'], self.on_position, qos_profile_sensor_data)
        self.create_subscription(Vector3, self.topics['attitude'], self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(String, self.topics['state'], self.on_state, 10)
        if self.use_tags and parent_state_topic:
            from mavros_msgs.msg import State     # only needed for this
            self.topics['parent_state'] = parent_state_topic
            self.create_subscription(State, parent_state_topic, self.on_parent_state, qos_profile_sensor_data)
        image_type = CompressedImage if compressed else Image
        self.create_subscription(image_type, image_topic, self.on_image, LATEST)

        base = f'/gcs/vision/{self.drone}/slam'
        self.pose_pub = self.create_publisher(PoseStamped, f'{base}/pose', 10)
        self.path_pub = self.create_publisher(Path, f'{base}/path', 1)
        self.map_pub = self.create_publisher(PointCloud2, f'{base}/map', 1)
        self.state_pub = self.create_publisher(String, f'{base}/state', 10)
        self.saved_pub = self.create_publisher(String, f'{base}/saved', 10)
        self.debug_pub = self.create_publisher(Image, f'{base}/debug', 1)
        self.mosaic_pub = self.create_publisher(Image, f'{base}/mosaic', 1)
        self.px4_pub = self.create_publisher(PoseStamped, f'/gcs/{self.drone}/vision', 10)
        self.create_timer(1.0, self.publish_map)
        self.create_timer(0.5, self.on_timer)

        self.path = Path()
        self.path.header.frame_id = self.frame_id
        self.writer = MosaicWriter(log=self._log)
        self.slam = None                # this flight's map (None while idle)
        self.mosaic = None
        self.flight = None
        self.flight_log = None
        self.used_names = set()         # flights' base names this run (files may still be writing)
        self.drone_state = None         # last /<drone>/state
        self.flying = None
        self.here = None                # (N, E, yaw) of the last pose, for the mosaic
        self.last_state = None
        self.last_forward_slot = None
        self.last_publish = 0.0
        self.proc_ms = 0.0
        self.image_size = None
        self.git = git_commit()

        self.get_logger().info(
            f'SLAM for {self.drone} on {image_type.__name__} {image_topic}; forwarding to PX4: '
            f'{"on" if self.forward else "off"}; mosaics in {self.mosaic_dir}, logs in {self.log_dir or "(off)"}')
        if self.require_armed:
            self.set_state('idle')
            self.get_logger().info(f'Idle until {self.topics["state"]} is one of {", ".join(self.flying_states)}')
        else:
            self.start_flight('mapping all the time (require_armed is false)')

    def _log(self, level, text):
        getattr(self.get_logger(), level)(text)
        self.event('log', level=level, text=text)

    def event(self, kind, **fields):
        log = self.flight_log
        if log is not None:
            log.event(kind, **fields)

    # ---------------------------------------------------------------- inputs

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)
            self.D = np.array(msg.d, dtype=float) if len(msg.d) else np.zeros(5)
            self.image_size = [int(msg.width), int(msg.height)]
            self.get_logger().info('Got camera intrinsics from camera_info')
            if self.flight is not None and self.slam is None:
                self.slam = GroundSlam(self.K, self.D, self.params)
            if self.flight_log is not None:
                self.flight_log.meta(self.log_meta())

    def on_position(self, msg):
        self.position = (msg.x, msg.y, msg.z)
        self.position_time = time.monotonic()
        if self.flight_log is not None:
            self.flight_log.pose(kind='position', v=list(self.position))

    def on_attitude(self, msg):
        self.rpy = (msg.x, msg.y, msg.z)
        self.rpy_time = time.monotonic()
        if self.flight_log is not None:
            self.flight_log.pose(kind='attitude', v=list(self.rpy))

    def on_parent_state(self, msg):
        self.parent_armed = bool(msg.armed)
        self.parent_state_time = time.monotonic()

    def tags_usable(self):
        """May the platform tags go into the SLAM now? Always, unless parent_state_topic is set:
        then only while the parent's latest state (under 5 s old) says disarmed."""
        if 'parent_state' not in self.topics:
            return True
        fresh = self.parent_state_time is not None and time.monotonic() - self.parent_state_time < 5.0
        allowed = fresh and not self.parent_armed
        if allowed != self.tags_allowed:
            self.tags_allowed = allowed
            why = ('parent disarmed' if allowed else
                   'parent armed (flying)' if fresh else f'no parent state on {self.topics["parent_state"]}')
            self.get_logger().info(f'Platform tags {"on" if allowed else "off"}: {why}')
            self.event('tags', allowed=allowed, why=why)
        return allowed

    def on_state(self, msg):
        state = msg.data.strip().lower()
        if state != self.drone_state:
            self.event('drone_state', state=state)
            self.drone_state = state
        flying = state in self.flying_states
        was, self.flying = self.flying, flying
        if was == flying:
            return
        if not self.require_armed:
            if was and not flying:
                self.end_flight(state)
                self.start_flight('mapping all the time (require_armed is false)')
        elif flying:
            self.start_flight(state if was is not None else f'already {state} when this node started')
        elif was:
            self.end_flight(state)

    def prior(self):
        """Camera pose from the flight controller, or None if its telemetry is stale."""
        now = time.monotonic()
        if (self.position is None or self.rpy is None
                or now - self.position_time > self.prior_timeout
                or now - self.rpy_time > self.prior_timeout):
            return None
        tf = CameraToLocal(self.r_body_cam, self.t_body_cam, self.position, self.rpy)
        return tf.r_ned_cam, tf.t_ned_cam

    # --------------------------------------------------------------- flights

    def start_flight(self, why):
        start = time.time()
        base = flight_name(self.mosaic_dir, start, self.log_dir, self.used_names)
        self.used_names.add(base)
        self.flight = {'start_wall': start, 'start_mono': time.monotonic(), 'base': base, 'saved_frames': 0}
        self.slam = GroundSlam(self.K, self.D, self.params) if self.K is not None else None
        self.mosaic = None
        self.path.poses.clear()
        self.here = None
        self.open_log(why)
        self.get_logger().info(f'New flight ({why}): new map, mosaic will be {self.flight["base"]}.png')
        self.set_state('waiting')

    def end_flight(self, why):
        flight, self.flight = self.flight, None
        if flight is None:
            return
        duration = time.monotonic() - flight['start_mono']
        if self.mosaic is None or not self.mosaic.frames:
            self.get_logger().warn(f'Flight over ({why}, {duration:.0f} s): nothing mapped, no mosaic saved. '
                                   f'SLAM never tracked above mosaic_min_height ({self.mosaic_min_height} m)')
        else:
            self.writer.wait()                   # an autosave may still be writing
            self.writer.save(flight['base'], self.mosaic, self.trail(), self.here, self.meta(flight, why))
            self.saved_pub.publish(String(data=flight['base'] + '.png'))
            self.get_logger().info(f'Flight over ({why}, {duration:.0f} s): saving {flight["base"]}.png')
        self.close_log(why, duration)
        self.slam = self.mosaic = None
        self.set_state('idle')

    def meta(self, flight, ended):
        meta = {
            'drone': self.drone,
            'takeoff': time.strftime('%Y-%m-%dT%H:%M:%S%z', time.localtime(flight['start_wall'])),
            'flight_s': round(time.monotonic() - flight['start_mono'], 1),
            'ended': ended,
            'frame': f'local frame of {self.drone} (its /position): north and east in metres',
            'slam_restarts': self.slam.resets if self.slam is not None else 0,
            'landmarks': int(len(self.slam.pts)) if self.slam is not None else 0,
        }
        anchor = self.slam.anchor if self.slam is not None else None
        if anchor is not None:
            meta['platform_north_east_m'] = [round(float(v), 3) for v in np.asarray(anchor[1])[:2]]
        return meta

    def trail(self):
        return [(ps.pose.position.x, ps.pose.position.y) for ps in self.path.poses]

    def set_state(self, state):
        if state != self.last_state:
            self.state_pub.publish(String(data=state))
            self.get_logger().info(f'SLAM {state}')
            self.event('slam_state', state=state)
            self.last_state = state

    # ----------------------------------------------------------- debug log

    def open_log(self, why):
        if not self.log_dir:
            return
        directory = os.path.join(self.log_dir, log_name(self.flight['base']))
        try:
            self.flight_log = FlightLog(directory, self.log_images, self.log_max_mb, log=self._log)
        except OSError as e:
            self.get_logger().error(f'No debug log this flight: {e}')
            return
        self.flight['log'] = directory
        self.flight_log.meta(self.log_meta())
        self.flight_log.event('flight_start', why=why, drone_state=self.drone_state)
        self.get_logger().info(f'Debug log: {directory}')

    def close_log(self, why, duration):
        log, self.flight_log = self.flight_log, None
        if log is None:
            return
        log.event('flight_end', why=why, seconds=round(duration, 1),
                  mosaic_frames=self.mosaic.frames if self.mosaic is not None else 0,
                  restarts=self.slam.resets if self.slam is not None else 0)
        if self.slam is not None and len(self.slam.pts):
            log.save_map(points=self.slam.pts, descriptors=self.slam.desc, keyframe=self.slam.kf_of,
                         seen=self.slam.seen, found=self.slam.found)
        log.close()
        self.get_logger().info(f'Debug log closed: {log.frames} frames, {log.images_written} images '
                               f'({log.bytes / 1e6:.0f} MB), {log.images_dropped} dropped')

    def log_meta(self):
        return {
            'node': 'child_slam',
            'drone': self.drone,
            'created': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
            'mosaic': self.flight['base'] + '.png' if self.flight else None,
            'params': self.param_values,
            'slam_params': asdict(self.params),
            'K': as_list(self.K), 'D': as_list(self.D), 'image_size': self.image_size,
            'calibration_file': self.calibration,
            'r_body_cam': as_list(self.r_body_cam), 't_body_cam': as_list(self.t_body_cam),
            'platform_layout': {str(i): {'center_m': [float(v) for v in c], 'rotation_deg': r, 'size_m': s}
                                for i, (c, r, s) in self.layout.items()},
            'flying_states': self.flying_states,
            'topics': self.topics,
            'versions': {'python': sys.version.split()[0], 'opencv': cv2.__version__, 'numpy': np.__version__},
            'git': self.git,
            'host': socket.gethostname(),
        }

    def log_frame(self, gray, msg, t, prior, tags, tag_ids, res, ms, painted, forwarded):
        now = time.monotonic()
        record = {
            'stamp': t,
            'encoding': getattr(msg, 'format', '') or getattr(msg, 'encoding', ''),
            'prior': None if prior is None else {'R_wc': as_list(prior[0]), 'c': as_list(prior[1])},
            'tags': None if tags is None else {'ids': tag_ids, 'obj': as_list(tags[0]), 'img': as_list(tags[1])},
            'telemetry': {
                'position': list(self.position) if self.position is not None else None,
                'position_age': round(now - self.position_time, 4) if self.position is not None else None,
                'attitude': list(self.rpy) if self.rpy is not None else None,
                'attitude_age': round(now - self.rpy_time, 4) if self.rpy is not None else None,
            },
            'proc_ms': round(ms, 2),
            'state': res.state, 'ok': bool(res.ok),
            'R_wc': as_list(res.R_wc) if res.ok else None,
            'c': as_list(res.c) if res.ok else None,
            'inliers': int(res.inliers), 'matches': int(res.matches), 'landmarks': int(res.landmarks),
            'features': int(len(res.features)), 'keyframe': bool(res.keyframe),
            'loop_closed': res.loop_closed, 'correction': float(res.correction),
            'tags_used': bool(res.tags_used), 'resets': int(self.slam.resets),
            'painted': bool(painted), 'forwarded': bool(forwarded),
        }
        if isinstance(msg, CompressedImage):
            # The camera's own bytes: smaller than a PNG, and what the SLAM decoded exactly.
            ext = '.png' if 'png' in msg.format.lower() else '.jpg'
            self.flight_log.frame(record, encoded=msg.data, ext=ext)
        else:
            self.flight_log.frame(record, gray)

    # ------------------------------------------------------------ processing

    def on_image(self, msg):
        if self.flight is None:
            return                               # not flying: nothing to do
        if self.slam is None:
            self.get_logger().warn('Waiting for camera intrinsics', throttle_duration_sec=5.0)
            if not self.flight.get('said_no_info'):
                self.flight['said_no_info'] = True
                self.event('warning', text=f'images but no intrinsics (camera_info on {self.topics["camera_info"]})')
            return
        if isinstance(msg, CompressedImage):
            gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        else:
            gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        if gray is None:
            self.get_logger().error('Cannot decode an image', throttle_duration_sec=5.0)
            if not self.flight.get('said_decode'):
                self.flight['said_decode'] = True
                self.event('error', text='cannot decode an image')
            return
        if self.image_size is None:
            self.image_size = [int(gray.shape[1]), int(gray.shape[0])]
            if self.flight_log is not None:
                self.flight_log.meta(self.log_meta())
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()
        t = stamp.sec + stamp.nanosec * 1e-9

        tags = tag_ids = None
        if self.use_tags and self.tags_usable():
            pts = aruco.platform_points(self.detector.detect(gray), self.layout)
            if pts is not None:
                tags, tag_ids = pts[:2], [int(i) for i in pts[2]]

        prior = self.prior()
        t0 = time.perf_counter()
        res = self.slam.process(gray, t, prior=prior, tags=tags)
        ms = 1000.0 * (time.perf_counter() - t0)
        self.proc_ms = 0.9 * self.proc_ms + 0.1 * ms

        self.set_state(res.state)
        if res.state == 'waiting':
            why = ('no flight controller telemetry' if prior is None else
                   f'camera {-prior[1][2]:.2f} m up (starts above {self.params.init_min_height} m), '
                   f'or too tilted or too few features')
            self.get_logger().info(f'Waiting to start the map: {why}', throttle_duration_sec=2.0)
        if res.loop_closed:
            self.get_logger().info(f'Loop closed on the {res.loop_closed}: moved {100 * res.correction:.1f} cm')
            self.event('loop_closed', on=res.loop_closed, correction=res.correction)

        painted = forwarded = False
        if res.ok:
            forwarded = self.publish_pose(stamp, res)
            if res.keyframe and -res.c[2] >= self.mosaic_min_height:
                if self.mosaic is None:
                    self.mosaic = GroundMosaic(self.slam.K, self.slam.D, self.mosaic_resolution, self.mosaic_max_px)
                painted = self.mosaic.add(gray, res.R_wc, res.c)
        if self.flight_log is not None:
            self.log_frame(gray, msg, t, prior, tags, tag_ids, res, ms, painted, forwarded)
        if self.debug and self.debug_pub.get_subscription_count():
            self.publish_debug(gray, res, tags)

    def publish_pose(self, stamp, res):
        """Publish the pose; returns whether it also went to PX4."""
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
        del self.path.poses[:-20000]
        if len(self.path.poses) % 5 == 0:
            self.path_pub.publish(self.path)

        # One pose per 1/px4_rate_hz slot: 25 fps in, ~20 Hz out.
        forwarded = False
        slot = int((stamp.sec + stamp.nanosec * 1e-9) / self.forward_period)
        if self.forward and slot != self.last_forward_slot:
            self.px4_pub.publish(msg)
            self.last_forward_slot = slot
            forwarded = True

        self.get_logger().info(
            f'N={p[0]:.2f} E={p[1]:.2f} U={-p[2]:.2f} inliers={res.inliers} '
            f'map={res.landmarks} tags={"yes" if res.tags_used else "no"} {self.proc_ms:.0f} ms',
            throttle_duration_sec=1.0)
        return forwarded

    # ------------------------------------------------------------- periodic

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

    def on_timer(self):
        now = time.monotonic()
        if self.flight is None or self.mosaic is None:
            return
        # Autosave into this flight's files, so a crash loses at most autosave_period.
        if (self.autosave_period > 0 and self.mosaic.frames != self.flight['saved_frames']
                and now - self.flight.get('saved_at', self.flight['start_mono']) >= self.autosave_period):
            if self.writer.save(self.flight['base'], self.mosaic, self.trail(), self.here,
                                self.meta(self.flight, 'autosave during the flight')):
                self.flight['saved_frames'] = self.mosaic.frames
                self.flight['saved_at'] = now
        if (self.publish_mosaic_image and self.mosaic_pub.get_subscription_count()
                and now - self.last_publish >= self.mosaic_publish_period):
            self.last_publish = now
            img = self.mosaic.render(self.trail(), self.here, self.mosaic_publish_max_px)
            msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            self.mosaic_pub.publish(msg)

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

    def finish(self):
        """Shutting down: save a flight in progress and its log, and let any write finish."""
        if self.flight is not None and self.mosaic is not None and self.mosaic.frames:
            self.writer.wait()
            self.writer.save(self.flight['base'], self.mosaic, self.trail(), self.here,
                             self.meta(self.flight, 'node stopped mid-flight'), background=False)
        if self.flight is not None:
            self.close_log('node stopped mid-flight', time.monotonic() - self.flight['start_mono'])
        self.writer.wait()


def main():
    # Our own Ctrl-C / SIGTERM handling, so a flight in progress is saved before exiting
    # (rclpy's handler would tear ROS down first, and SIGTERM would skip `finally`).
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = SlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # ros2 launch follows Ctrl-C with SIGTERM after 5 s: don't let it cut the save short.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.finish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
