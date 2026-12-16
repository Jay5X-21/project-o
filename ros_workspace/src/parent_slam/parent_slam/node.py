#!/usr/bin/env python3
"""Ground reconstruction on the parent's Jetson: the child's ground SLAM on the RealSense.

    ros2 launch parent_slam parent_slam.launch.py

Runs the child's planar ORB SLAM (opossum_gcs/ground_slam.py) on the parent's downward
RealSense, started and kept honest by the drone's own pose from MAVROS, and stitches the
keyframes into a top-down picture of the ground (opossum_gcs/mosaic.py).

One mosaic per flight. Arming starts a new map and a new mosaic; disarming saves it to a
new file, so you can fly from QGroundControl and leave this running in the background:
    <mosaic_dir>/mosaic_<takeoff time>.png        the ground, north up, grey, lossless
    <mosaic_dir>/mosaic_<takeoff time>_track.jpg  the same with the flight path
    <mosaic_dir>/mosaic_<takeoff time>.json       metres per pixel, local N / E of the corner
While flying it also saves to those files every autosave_period, so a crash or a pulled
battery loses at most that much. Stopping the node (Ctrl-C) mid-flight saves too.
While disarmed it does nothing (require_armed: false maps all the time instead, for
carrying it around by hand; then each disarm still starts a new file).

Each flight also writes a debug log to <log_dir>/flight_<takeoff time>/ (flight_log.py):
every frame the SLAM processed (lossless), the MAVROS pose and prior it was given, its
result and timing, all MAVROS poses and state changes, events and the final map. Replay it
on a laptop, no ROS: ros2 run parent_slam replay <that folder> (replay.py).

Subscribes (MAVROS in mavros_namespace: /mavros on our Jetson, '' if it runs at the root)
    <image_topic>                      sensor_msgs/Image (or CompressedImage if `compressed`)
    <camera_info_topic>                sensor_msgs/CameraInfo
    <mavros>/local_position/pose       geometry_msgs/PoseStamped (ENU): the prior
    <mavros>/state                     mavros_msgs/State: armed starts / ends a flight
    <mavros>/global_position/gp_origin geographic_msgs/GeoPointStamped: written to the .json

Publishes (under topic_prefix, default /parent_slam; frame `frame_id`: x North, y East, z Up)
    pose               PoseStamped   flight controller pose from the SLAM (camera capture time)
    path               nav_msgs/Path
    state              String        idle, waiting, tracking or lost
    saved              String        path of each mosaic written at a disarm
    mosaic/compressed  CompressedImage  the mosaic so far, JPEG, only while someone watches
    debug/compressed   CompressedImage  features (grey), tracked (green), new (blue), if enabled
"""

import math
import os
import signal
import socket
import subprocess
import sys
import time
from dataclasses import asdict, fields

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String

from opossum_gcs.geometry import camera_mount, rotation_to_quaternion
from opossum_gcs.ground_slam import GroundSlam, SlamParams
from opossum_gcs.mosaic import GroundMosaic
from parent_slam.core import (MosaicWriter, body_from_camera, camera_prior, flight_name, heading,
                              intrinsics, to_gray)
from parent_slam.flight_log import FlightLog, as_list

try:
    from geographic_msgs.msg import GeoPointStamped
except ImportError:                 # only for the origin in the .json
    GeoPointStamped = None

# Newest frame only: when a frame takes longer than the frame period, skip ahead.
LATEST = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)


class ParentSlam(Node):

    def __init__(self):
        super().__init__('parent_slam')

        self.param_values = {}

        def p(name, default):
            value = self.declare_parameter(name, default).value
            self.param_values[name] = value
            return value

        mavros = p('mavros_namespace', '/mavros').rstrip('/')
        image_topic = p('image_topic', '/camera/camera/infra1/image_rect_raw')
        info_topic = p('camera_info_topic', '/camera/camera/infra1/camera_info')
        compressed = p('compressed', False)
        camera_yaw_deg = p('camera_yaw_deg', 0.0)
        camera_offset = p('camera_offset', [0.0, 0.0, 0.0])
        self.ground_up = p('ground_height', 0.0)
        self.prior_timeout = p('prior_timeout', 0.5)
        self.require_armed = p('require_armed', True)
        self.mosaic_dir = os.path.expanduser(p('mosaic_dir', '~/opossum_mosaics'))
        self.mosaic_resolution = p('mosaic_resolution', 0.01)
        self.mosaic_max_px = p('mosaic_max_px', 4000)
        self.mosaic_min_height = p('mosaic_min_height', 0.5)
        self.autosave_period = p('autosave_period', 30.0)
        self.mosaic_publish_period = p('mosaic_publish_period', 2.0)
        self.mosaic_publish_max_px = p('mosaic_publish_max_px', 1000)
        self.debug = p('publish_debug_image', False)
        prefix = p('topic_prefix', '/parent_slam').rstrip('/')
        self.frame_id = p('frame_id', 'parent/local')
        self.log_dir = os.path.expanduser(p('log_dir', '~/opossum_logs'))
        self.log_images = p('log_images', True)
        self.log_max_mb = p('log_max_mb', 3000.0)
        self.topics = {'image': image_topic, 'camera_info': info_topic, 'compressed': compressed,
                       'pose': f'{mavros}/local_position/pose', 'state': f'{mavros}/state'}

        defaults = SlamParams()
        self.params = SlamParams(**{f.name: p(f.name, getattr(defaults, f.name)) for f in fields(SlamParams)})
        self.r_body_cam, self.t_body_cam = camera_mount(camera_yaw_deg, camera_offset)

        self.create_subscription(CompressedImage if compressed else Image, image_topic, self.on_image, LATEST)
        self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, f'{mavros}/local_position/pose', self.on_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(State, f'{mavros}/state', self.on_state, qos_profile_sensor_data)
        if GeoPointStamped is not None:
            self.create_subscription(GeoPointStamped, f'{mavros}/global_position/gp_origin', self.on_origin,
                                     qos_profile_sensor_data)

        self.pose_pub = self.create_publisher(PoseStamped, f'{prefix}/pose', 10)
        self.path_pub = self.create_publisher(Path, f'{prefix}/path', 1)
        self.state_pub = self.create_publisher(String, f'{prefix}/state', 10)
        self.saved_pub = self.create_publisher(String, f'{prefix}/saved', 10)
        self.mosaic_pub = self.create_publisher(CompressedImage, f'{prefix}/mosaic/compressed', 1)
        self.debug_pub = self.create_publisher(CompressedImage, f'{prefix}/debug/compressed', 1)
        self.create_timer(1.0, self.on_timer)

        self.writer = MosaicWriter(log=self._log)
        self.K = self.D = None
        self.image_size = None
        self.flight_log = None          # this flight's debug log (flight_log.py)
        self.mavros_state = None        # (connected, armed, mode) last seen
        self.git = git_commit()
        self.pose = None                # (position ENU, orientation xyzw)
        self.pose_time = -1e9
        self.armed = None
        self.origin = None              # (lat, lon, alt) of the local frame's origin
        self.flight = None              # the current flight's bookkeeping, None while idle
        self.slam = self.mosaic = None
        self.path = Path()
        self.path.header.frame_id = self.frame_id
        self.here = None
        self.last_state = None
        self.proc_ms = 0.0
        self.last_publish = 0.0

        self.get_logger().info(
            f'Ground SLAM on {image_topic}, pose from {mavros or ""}/local_position/pose. '
            f'Mosaics go to {self.mosaic_dir}, a new one at every '
            f'{"disarm" if self.require_armed else "disarm (mapping all the time)"}.')
        if self.require_armed:
            self.set_state('idle')
        else:
            self.start_flight('require_armed is false: mapping now')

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
            self.K, self.D = intrinsics(msg.k, msg.d)
            self.image_size = [msg.width, msg.height]
            self.get_logger().info(f'Camera {msg.width}x{msg.height}, fx {self.K[0, 0]:.0f} px')
            if self.flight is not None and self.slam is None:
                self.slam = GroundSlam(self.K, self.D, self.params)
            if self.flight_log is not None:
                self.flight_log.meta(self.log_meta())

    def on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.pose = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        self.pose_time = time.monotonic()
        if self.flight_log is not None:
            st = msg.header.stamp
            self.flight_log.pose(stamp=st.sec + st.nanosec * 1e-9, p=list(self.pose[0]), q=list(self.pose[1]))

    def on_origin(self, msg):
        self.origin = (msg.position.latitude, msg.position.longitude, msg.position.altitude)

    def on_state(self, msg):
        seen = (bool(msg.connected), bool(msg.armed), msg.mode)
        changed, self.mavros_state = seen != self.mavros_state, seen
        if msg.connected:
            self.flights_on(bool(msg.armed))
        if changed:
            self.event('mavros_state', connected=seen[0], armed=seen[1], mode=seen[2])

    def flights_on(self, armed):
        was, self.armed = self.armed, armed
        if not self.require_armed:
            if was and not self.armed:
                self.end_flight('disarmed')
                self.start_flight('mapping on (require_armed is false)')
            return
        if self.armed and not was:
            self.start_flight('armed' if was is not None else 'already armed when this node started')
        elif was and not self.armed:
            self.end_flight('disarmed')

    def prior(self):
        """Camera pose from the flight controller, or None if it is stale."""
        if self.pose is None or time.monotonic() - self.pose_time > self.prior_timeout:
            return None
        return camera_prior(*self.pose, self.r_body_cam, self.t_body_cam, self.ground_up)

    # --------------------------------------------------------------- flights

    def start_flight(self, why):
        start = time.time()
        self.flight = {'start_wall': start, 'start_mono': time.monotonic(),
                       'base': flight_name(self.mosaic_dir, start), 'saved_frames': 0}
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

    # ----------------------------------------------------------- debug log

    def open_log(self, why):
        if not self.log_dir:
            return
        stem = os.path.basename(self.flight['base']).replace('mosaic_', 'flight_', 1)
        directory = os.path.join(self.log_dir, stem)
        try:
            self.flight_log = FlightLog(directory, self.log_images, self.log_max_mb, log=self._log)
        except OSError as e:
            self.get_logger().error(f'No debug log this flight: {e}')
            return
        self.flight['log'] = directory
        self.flight_log.meta(self.log_meta())
        self.flight_log.event('flight_start', why=why)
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
            'node': 'parent_slam',
            'created': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
            'mosaic': self.flight['base'] + '.png' if self.flight else None,
            'params': self.param_values,
            'slam_params': asdict(self.params),
            'K': as_list(self.K), 'D': as_list(self.D), 'image_size': self.image_size,
            'r_body_cam': as_list(self.r_body_cam), 't_body_cam': as_list(self.t_body_cam),
            'ground_up': self.ground_up,
            'topics': self.topics,
            'versions': {'python': sys.version.split()[0], 'opencv': cv2.__version__, 'numpy': np.__version__},
            'git': self.git,
            'host': socket.gethostname(),
        }

    def meta(self, flight, ended):
        meta = {
            'takeoff': time.strftime('%Y-%m-%dT%H:%M:%S%z', time.localtime(flight['start_wall'])),
            'flight_s': round(time.monotonic() - flight['start_mono'], 1),
            'ended': ended,
            'frame': 'PX4 local frame of the parent: north and east in metres from its origin',
            'slam_restarts': self.slam.resets if self.slam is not None else 0,
            'landmarks': int(len(self.slam.pts)) if self.slam is not None else 0,
        }
        if self.origin is not None:
            meta['local_origin_lat_lon_alt'] = list(self.origin)
        return meta

    def trail(self):
        return [(ps.pose.position.x, ps.pose.position.y) for ps in self.path.poses]

    def set_state(self, state):
        if state != self.last_state:
            self.state_pub.publish(String(data=state))
            self.get_logger().info(f'SLAM {state}')
            self.event('slam_state', state=state)
            self.last_state = state

    # ------------------------------------------------------------ processing

    def on_image(self, msg):
        if self.flight is None:
            return                               # disarmed: nothing to do
        if self.slam is None:
            self.get_logger().warn('Waiting for camera_info', throttle_duration_sec=5.0)
            if not self.flight.get('said_no_info'):
                self.flight['said_no_info'] = True
                self.event('warning', text=f'images but no camera_info on {self.topics["camera_info"]}')
            return
        if isinstance(msg, CompressedImage):
            gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        else:
            gray = to_gray(msg.encoding, msg.height, msg.width, msg.step, msg.data, msg.is_bigendian)
        if gray is None:
            self.get_logger().error(f'Cannot read {msg.encoding} images', throttle_duration_sec=5.0)
            if not self.flight.get('said_encoding'):
                self.flight['said_encoding'] = True
                self.event('error', text=f'cannot read {msg.encoding} images')
            return
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()

        prior = self.prior()
        t_img = stamp.sec + stamp.nanosec * 1e-9
        t0 = time.perf_counter()
        res = self.slam.process(gray, t_img, prior=prior)
        ms = 1000.0 * (time.perf_counter() - t0)
        self.proc_ms = 0.9 * self.proc_ms + 0.1 * ms

        self.set_state(res.state)
        if res.state == 'waiting':
            why = ('no MAVROS pose' if prior is None else
                   f'camera {-prior[1][2]:.2f} m up (starts above {self.params.init_min_height} m), '
                   f'or too tilted or too few features')
            self.get_logger().info(f'Waiting to start the map: {why}', throttle_duration_sec=5.0)
        if res.loop_closed:
            self.get_logger().info(f'Loop closed: moved {100 * res.correction:.1f} cm')
            self.event('loop_closed', on=res.loop_closed, correction=res.correction)
        painted = False
        if res.ok:
            self.publish_pose(stamp, res, prior)
            if res.keyframe and -res.c[2] >= self.mosaic_min_height:
                if self.mosaic is None:
                    self.mosaic = GroundMosaic(self.slam.K, self.slam.D, self.mosaic_resolution, self.mosaic_max_px)
                painted = self.mosaic.add(gray, res.R_wc, res.c)
        if self.flight_log is not None:
            self.log_frame(gray, t_img, msg, prior, res, ms, painted)
        if self.debug and self.debug_pub.get_subscription_count():
            self.publish_debug(gray, res)

    def log_frame(self, gray, t_img, msg, prior, res, ms, painted):
        mavros = None
        if self.pose is not None:
            mavros = {'p': list(self.pose[0]), 'q': list(self.pose[1]),
                      'age': round(time.monotonic() - self.pose_time, 4)}
        self.flight_log.frame({
            'stamp': t_img,
            'encoding': getattr(msg, 'encoding', getattr(msg, 'format', '')),
            'prior': None if prior is None else {'R_wc': as_list(prior[0]), 'c': as_list(prior[1])},
            'mavros': mavros,
            'proc_ms': round(ms, 2),
            'state': res.state, 'ok': bool(res.ok),
            'R_wc': as_list(res.R_wc) if res.ok else None,
            'c': as_list(res.c) if res.ok else None,
            'inliers': int(res.inliers), 'matches': int(res.matches), 'landmarks': int(res.landmarks),
            'features': int(len(res.features)), 'keyframe': bool(res.keyframe),
            'loop_closed': res.loop_closed, 'correction': float(res.correction),
            'resets': int(self.slam.resets), 'painted': bool(painted),
        }, gray)

    def publish_pose(self, stamp, res, prior):
        R_wb, p = body_from_camera(res.R_wc, res.c, self.r_body_cam, self.t_body_cam)
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.pose.position.x, msg.pose.position.y = float(p[0]), float(p[1])
        msg.pose.position.z = float(-p[2] + self.ground_up)
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = rotation_to_quaternion(R_wb)
        self.pose_pub.publish(msg)
        self.here = (float(p[0]), float(p[1]), heading(R_wb))

        self.path.header.stamp = stamp
        self.path.poses.append(msg)
        del self.path.poses[:-20000]
        if len(self.path.poses) % 5 == 0:
            self.path_pub.publish(self.path)

        gap = ''
        if prior is not None:
            _, ekf = body_from_camera(prior[0], prior[1], self.r_body_cam, self.t_body_cam)
            gap = f' | {math.hypot(*(p[:2] - ekf[:2])):.2f} m from the EKF'
        self.get_logger().info(
            f'N={p[0]:.2f} E={p[1]:.2f} U={-p[2]:.2f} inliers={res.inliers} map={res.landmarks} '
            f'{self.proc_ms:.0f} ms{gap}', throttle_duration_sec=2.0)

    # ------------------------------------------------------------- periodic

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
        if (self.mosaic_pub.get_subscription_count()
                and now - self.last_publish >= self.mosaic_publish_period):
            self.last_publish = now
            img = self.mosaic.render(self.trail(), self.here, self.mosaic_publish_max_px)
            self.mosaic_pub.publish(self.jpeg(img, 80))

    def jpeg(self, img, quality):
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.format = 'jpeg'
        msg.data = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()
        return msg

    def publish_debug(self, gray, res):
        img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for u, v in res.features.astype(int):
            cv2.circle(img, (int(u), int(v)), 1, (160, 160, 160), -1)
        for u, v in res.inlier_uv.astype(int):
            cv2.circle(img, (int(u), int(v)), 3, (0, 220, 0), 1)
        for u, v in res.new_uv.astype(int):
            cv2.circle(img, (int(u), int(v)), 2, (255, 120, 0), -1)
        text = f'{res.state}  inliers {res.inliers}/{res.matches}  map {res.landmarks}'
        if res.ok:
            text += f'  h {-res.c[2]:.2f} m'
        cv2.putText(img, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
        self.debug_pub.publish(self.jpeg(img, 70))

    def finish(self):
        """Shutting down: save a flight in progress and its log, and let any write finish."""
        if self.flight is not None and self.mosaic is not None and self.mosaic.frames:
            self.writer.wait()
            self.writer.save(self.flight['base'], self.mosaic, self.trail(), self.here,
                             self.meta(self.flight, 'node stopped mid-flight'), background=False)
        if self.flight is not None:
            self.close_log('node stopped mid-flight', time.monotonic() - self.flight['start_mono'])
        self.writer.wait()


def git_commit():
    """The repo's commit this code came from, if it can tell (for the debug log)."""
    try:
        here = os.path.dirname(os.path.abspath(__file__))
        out = subprocess.run(['git', '-C', here, 'rev-parse', '--short', 'HEAD'],
                             capture_output=True, text=True, timeout=2.0)
        return out.stdout.strip() or None
    except Exception:
        return None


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
    node = ParentSlam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
