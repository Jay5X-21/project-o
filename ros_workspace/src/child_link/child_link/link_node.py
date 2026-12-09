#!/usr/bin/env python3
"""The child drone's link: its ROS 2 topics on the GCS, MAVLink to its PX4 over Wi-Fi.

Replaces the ESP32-C6 firmware and the micro-ROS agent. The topics, their QoS and the flight
logic (flight.py) are the C6's, so the coordinator, child_teleop, child_ball_test and the
RViz panel work unchanged. On the drone, child/pi/opossum_mavlink.py relays this node's
MAVLink to PX4's TELEM port, repeats the last setpoint through short Wi-Fi dropouts, lands
PX4 if the GCS stays silent, and answers PX4's TIMESYNC.

    ros2 run child_link child_link                          # drone 1, UDP port 14550
    ros2 run child_link child_link --ros-args -p drone_id:=2 -p port:=14551

Subscribes (best effort, like the C6)
    /gcs/drone_<ID>/command   std_msgs/String   COMMAND_ARM, COMMAND_MISSION_START, COMMAND_ELAND, ...
    /gcs/drone_<ID>/config    std_msgs/String   CONFIG_SOURCE_RC, CONFIG_SOURCE_GCS
    /gcs/drone_<ID>/control   PoseStamped       setpoint: N, E, Up (m) and yaw
    /gcs/drone_<ID>/velocity  Twist             linear: N, E, Up (m/s); angular.z: yaw rate
                                                (rad/s, clockwise like PX4's yaw). Sent to PX4 at
                                                once; the drone holds where it is when they stop
    /gcs/drone_<ID>/vision    PoseStamped       ground SLAM pose (slam_node, forward_to_px4),
                                                sent to PX4 as VISION_POSITION_ESTIMATE
Publishes
    /drone_<ID>/state         std_msgs/String   on change and every 2 s
    /drone_<ID>/position      Vector3           N, E, Up (m); best effort; as PX4 sends it (50 Hz)
    /drone_<ID>/velocity      Vector3           NED (m/s), with each position
    /drone_<ID>/attitude      Vector3           roll, pitch, yaw (rad); as PX4 sends it (10 Hz)
    /drone_<ID>/battery       std_msgs/Int8     % remaining, -1 unknown; every 5 s

Needs pymavlink (python3 -m pip install pymavlink).
"""
import math
import os
import threading
import time
from dataclasses import fields

# Before pymavlink loads its message set: MAVLink 2, PX4's common messages.
os.environ.setdefault('MAVLINK20', '1')
os.environ.setdefault('MAVLINK_DIALECT', 'common')

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from pymavlink import mavutil
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int8, String

from child_link.flight import FlightLogic, FlightParams

mavlink = mavutil.mavlink

# The C6's QoS: its subscriptions were best effort (they match any publisher), and
# /position was its only best-effort publisher.
BEST_EFFORT = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
RELIABLE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)

POSITION_ONLY = 0b0000111111111000     # SET_POSITION_TARGET_LOCAL_NED type_mask: x, y, z
POSITION_YAW = 0b0000101111111000      # x, y, z and yaw
VELOCITY_YAW_RATE = 0b0000010111000111 # vx, vy, vz and yaw rate
FORCE_DISARM = 21196.0                 # MAV_CMD_COMPONENT_ARM_DISARM param2: disarm in flight
PX4_MAIN_MODES = {1: 'MANUAL', 2: 'ALTCTL', 3: 'POSCTL', 4: 'AUTO', 5: 'ACRO',
                  6: 'OFFBOARD', 7: 'STABILIZED', 8: 'RATTITUDE'}


def quaternion_to_euler(x, y, z, w):
    """Roll, pitch, yaw (rad) of a quaternion, aerospace (Z-Y-X) order."""
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


class ChildLink(Node):

    def __init__(self):
        super().__init__('child_link')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.drone_id = p('drone_id', 1)
        port = p('port', 14550)
        self.px4_sysid = p('px4_sysid', 1)
        self.px4_compid = p('px4_compid', 1)
        sysid = p('sysid', 42)                          # the relay on the drone uses the same ids
        compid = p('compid', 200)
        self.link_timeout = p('link_timeout', 2.0)      # s without PX4 telemetry: land (like the C6)
        self.position_rate = p('position_rate_hz', 50.0)
        self.attitude_rate = p('attitude_rate_hz', 10.0)
        self.vision_max_age = p('vision_max_age', 0.5)  # s: older SLAM poses are dropped
        self.vision_reset_gap = p('vision_reset_gap', 1.0)      # s gap or...
        self.vision_reset_jump = p('vision_reset_jump', 0.3)    # m jump: EKF2 takes the pose as a reset
        params = FlightParams(**{f.name: float(p(f.name, f.default)) for f in fields(FlightParams)})

        self.logic = FlightLogic(params, self._log)
        self.published_state = None

        d = f'drone_{self.drone_id}'
        self.state_pub = self.create_publisher(String, f'/{d}/state', RELIABLE)
        self.battery_pub = self.create_publisher(Int8, f'/{d}/battery', RELIABLE)
        self.attitude_pub = self.create_publisher(Vector3, f'/{d}/attitude', RELIABLE)
        self.position_pub = self.create_publisher(Vector3, f'/{d}/position', BEST_EFFORT)
        self.velocity_pub = self.create_publisher(Vector3, f'/{d}/velocity', RELIABLE)
        self.create_subscription(String, f'/gcs/{d}/command', self.on_command, BEST_EFFORT)
        self.create_subscription(String, f'/gcs/{d}/config', self.on_config, BEST_EFFORT)
        self.create_subscription(PoseStamped, f'/gcs/{d}/control', self.on_control, BEST_EFFORT)
        self.create_subscription(Twist, f'/gcs/{d}/velocity', self.on_velocity, BEST_EFFORT)
        self.create_subscription(PoseStamped, f'/gcs/{d}/vision', self.on_vision, BEST_EFFORT)

        # PX4 telemetry, written by the receive thread
        self.battery = -1
        self.px4_armed = False
        self.px4_mode = 0
        self.last_rx = None             # time.monotonic() of the last message from PX4
        self.link_up = False
        self.counts = {'position': 0, 'vision': 0, 'vision_stale': 0}
        self.vision_age_sum = 0.0
        self.vision_reset = 0
        self.last_vision = None         # (stamp, N, E, Up) of the last pose sent
        self.refused_rates = set()      # SET_MESSAGE_INTERVAL refusals already reported

        self.send_lock = threading.Lock()
        self.mav = mavutil.mavlink_connection(f'udpin:0.0.0.0:{port}', source_system=sysid,
                                              source_component=compid)
        self.running = True
        self.rx_thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.rx_thread.start()

        self.create_timer(0.05, self.on_tick)               # 20 Hz setpoint stream, like the C6
        self.create_timer(0.5, self.send_keepalive)
        self.create_timer(2.0, lambda: self.publish_state(force=True))
        self.create_timer(5.0, self.on_slow_timer)
        self.publish_state(force=True)
        self.get_logger().info(
            f'{d}: listening for the drone on udp port {port}; topics /gcs/{d}/... and /{d}/...')

    # GCS -> drone

    def on_command(self, msg):
        self.get_logger().info(f'command: {msg.data.strip()}')
        self.run(self.logic.command(msg.data, time.monotonic()))

    def on_config(self, msg):
        self.get_logger().info(f'config: {msg.data.strip()}')
        self.run(self.logic.config(msg.data, time.monotonic()))

    def on_control(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        # Yaw about Z, as the C6 read it: identity = 0 = North, clockwise positive.
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.run(self.logic.control(p.x, p.y, p.z, yaw, time.monotonic()))

    def on_velocity(self, msg):
        v = (msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z)
        if not all(math.isfinite(x) for x in v):
            self.get_logger().warn(f'velocity ignored: {v}', throttle_duration_sec=2.0)
            return
        self.run(self.logic.velocity(*v, time.monotonic()))

    def on_tick(self):
        now = time.monotonic()
        if self.last_rx is not None:
            up = now - self.last_rx < self.link_timeout
            if self.link_up and not up:
                self.get_logger().error(f'no MAVLink from the drone for {self.link_timeout:.1f} s')
                self.run(self.logic.link_lost(now))
            elif up and not self.link_up:
                self.get_logger().info('drone link up')
            self.link_up = up
        self.run(self.logic.tick(now))

    def run(self, actions):
        """Sends FlightLogic's actions to PX4, then publishes the state if it changed."""
        for action in actions:
            kind = action[0]
            if kind == 'setpoint':
                _, x, y, z, yaw = action
                self.send(lambda m: m.set_position_target_local_ned_send(
                    self.boot_ms(), self.px4_sysid, self.px4_compid, mavlink.MAV_FRAME_LOCAL_NED,
                    POSITION_ONLY if yaw is None else POSITION_YAW,
                    x, y, z, 0, 0, 0, 0, 0, 0, yaw or 0.0, 0))
            elif kind == 'velocity':
                _, vx, vy, vz, yaw_rate = action
                self.send(lambda m: m.set_position_target_local_ned_send(
                    self.boot_ms(), self.px4_sysid, self.px4_compid, mavlink.MAV_FRAME_LOCAL_NED,
                    VELOCITY_YAW_RATE, 0, 0, 0, vx, vy, vz, 0, 0, 0, 0, yaw_rate))
            elif kind == 'mode':
                self.get_logger().info(f'PX4 mode -> {PX4_MAIN_MODES.get(action[1] >> 16, action[1])}')
                self.send(lambda m: m.set_mode_send(
                    self.px4_sysid, mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, action[1]))
            elif kind == 'arm':
                self.get_logger().info('PX4 arm' if action[1] else 'PX4 disarm')
                self.command_long(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0 if action[1] else 0.0)
            elif kind == 'kill':
                self.get_logger().warn('PX4 KILL (force disarm)')
                self.command_long(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0, FORCE_DISARM)
            elif kind == 'land':
                self.get_logger().warn('PX4 land')
                nan = float('nan')
                self.command_long(mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, nan, nan, nan)
        self.publish_state()

    def command_long(self, command, *params):
        params = (list(params) + [0.0] * 7)[:7]
        self.send(lambda m: m.command_long_send(self.px4_sysid, self.px4_compid, command, 0, *params))

    def send(self, pack_and_send):
        with self.send_lock:
            try:
                pack_and_send(self.mav.mav)
            except OSError as e:            # no route to the drone right now
                self.get_logger().warn(f'send failed: {e}', throttle_duration_sec=5.0)

    def send_keepalive(self):
        # The heartbeat says who this is; SYSTEM_TIME gives the relay the GCS clock for TIMESYNC.
        self.send(lambda m: m.heartbeat_send(mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                             mavlink.MAV_AUTOPILOT_INVALID, 0, 0, mavlink.MAV_STATE_ACTIVE))
        self.send(lambda m: m.system_time_send(int(time.time() * 1e6), self.boot_ms()))

    def on_slow_timer(self):
        # Ask for telemetry again every 5 s, so it survives a PX4 reboot (as the C6 did).
        for msg_id, rate in ((mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, self.position_rate),
                             (mavlink.MAVLINK_MSG_ID_ATTITUDE, self.attitude_rate),
                             (mavlink.MAVLINK_MSG_ID_BATTERY_STATUS, 1.0)):
            self.command_long(mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / rate)
        self.battery_pub.publish(Int8(data=max(-128, min(127, int(self.battery)))))

        c = self.counts
        if self.last_rx is None:
            link = 'no MAVLink from the drone yet (is opossum-mavlink running, with this GCS IP?)'
        else:
            mode = PX4_MAIN_MODES.get((self.px4_mode >> 16) & 0xFF, 'mode ?')
            link = (f'PX4 {"ARMED" if self.px4_armed else "disarmed"} {mode}, '
                    f'{c["position"] / 5.0:.0f} positions/s')
        vision = ''
        if c['vision'] or c['vision_stale']:
            age = 1000 * self.vision_age_sum / c['vision'] if c['vision'] else 0.0
            vision = f' | vision {c["vision"] / 5.0:.0f}/s, age {age:.0f} ms, stale {c["vision_stale"]}'
        self.get_logger().info(f'{self.logic.state} | {link}{vision}')
        self.counts = dict.fromkeys(c, 0)
        self.vision_age_sum = 0.0

    def on_vision(self, msg):
        """Ground SLAM pose -> VISION_POSITION_ESTIMATE. The stamp is the image's capture time
        on this machine's clock; the relay's TIMESYNC lets PX4 convert it to its own."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = time.time() - stamp
        if not -0.05 <= age <= self.vision_max_age:     # a few ms early: clock mapping error
            self.counts['vision_stale'] += 1
            return
        p, q = msg.pose.position, msg.pose.orientation
        roll, pitch, yaw = quaternion_to_euler(q.x, q.y, q.z, q.w)   # NED <- FRD
        last = self.last_vision
        if last is not None and (stamp - last[0] > self.vision_reset_gap or
                                 math.dist((p.x, p.y, p.z), last[1:]) > self.vision_reset_jump):
            self.vision_reset = (self.vision_reset + 1) & 0xFF   # EKF2: take this as a reset
        self.last_vision = (stamp, p.x, p.y, p.z)
        covariance = [float('nan')] + [0.0] * 20                 # unknown: EKF2 uses EKF2_EVP_NOISE
        self.send(lambda m: m.vision_position_estimate_send(
            int(stamp * 1e6), p.x, p.y, -p.z, roll, pitch, yaw, covariance, self.vision_reset))
        self.counts['vision'] += 1
        self.vision_age_sum += age

    # Drone -> GCS

    def receive_loop(self):
        while self.running:
            try:
                msg = self.mav.recv_match(blocking=True, timeout=0.2)
            except Exception as e:          # a malformed datagram must not stop telemetry
                self.get_logger().warn(f'receive: {e}', throttle_duration_sec=5.0)
                continue
            if msg is None or msg.get_srcSystem() != self.px4_sysid:
                continue
            self.last_rx = time.monotonic()
            kind = msg.get_type()
            if kind == 'LOCAL_POSITION_NED':
                up = -msg.z
                self.logic.position = (msg.x, msg.y, up)
                self.position_pub.publish(Vector3(x=msg.x, y=msg.y, z=up))
                self.velocity_pub.publish(Vector3(x=msg.vx, y=msg.vy, z=msg.vz))
                self.counts['position'] += 1
            elif kind == 'ATTITUDE':
                self.logic.yaw = msg.yaw
                self.attitude_pub.publish(Vector3(x=msg.roll, y=msg.pitch, z=msg.yaw))
            elif kind == 'BATTERY_STATUS':
                self.battery = msg.battery_remaining
            elif kind == 'HEARTBEAT' and msg.get_srcComponent() == self.px4_compid:
                self.px4_armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.px4_mode = msg.custom_mode
            elif kind == 'STATUSTEXT':
                level = 'warn' if msg.severity <= mavlink.MAV_SEVERITY_WARNING else 'info'
                self._log(level, f'PX4: {msg.text}')
            elif kind == 'COMMAND_ACK' and msg.result != mavlink.MAV_RESULT_ACCEPTED:
                if msg.command == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL:
                    if msg.result in self.refused_rates:
                        continue                # asked every 5 s: report it once
                    self.refused_rates.add(msg.result)
                name = mavlink.enums['MAV_CMD'].get(msg.command)
                result = mavlink.enums['MAV_RESULT'].get(msg.result)
                self._log('warn', f'PX4 refused {name.name if name else msg.command}: '
                                  f'{result.name if result else msg.result}')

    def publish_state(self, force=False):
        state = self.logic.state
        if force or state != self.published_state:
            self.state_pub.publish(String(data=state))
            self.published_state = state

    def boot_ms(self):
        return int(time.monotonic() * 1000) & 0xFFFFFFFF

    def _log(self, level, text):
        logger = self.get_logger()
        {'info': logger.info, 'warn': logger.warn, 'error': logger.error}[level](text)

    def destroy_node(self):
        self.running = False
        self.rx_thread.join(timeout=1.0)
        self.mav.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ChildLink()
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
