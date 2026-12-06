#!/usr/bin/env python3
"""Visual servo: hold the child `hover_height` (0.3 m) above the platform centre.

The child sits on the platform when this starts. It arms and takes off with
the firmware's own climb, then comes down to `search_height` above the launch
point until child_vision sees the platform markers. From then on it servos
onto the point `hover_height` above the platform centre and holds there (see
servo.py). Ctrl-C sends `stop_command` (land in place by default); before
takeoff it disarms instead.

Run it together with child_vision:
    ros2 launch opossum_gcs vision.launch.py
    ros2 launch opossum_gcs platform_servo.launch.py

Subscribes
    /gcs/servo/<drone>/takeoff    Empty
    /gcs/vision/<drone>/platform  PoseStamped  from vision_node
    /<drone>/position, /<drone>/attitude, /<drone>/state
Publishes
    /gcs/<drone>/command          String       COMMAND_ARM, COMMAND_MISSION_START, ...
    /gcs/<drone>/control          PoseStamped  setpoint N, E, Up + yaw
    /gcs/servo/<drone>/status     String       phase, as above
    /gcs/servo/<drone>/error      Vector3      drone minus hover point (N, E, Up), while servoing
    /gcs/servo/<drone>/target     PoseStamped  hover point (filtered platform centre + hover_height)
"""

import signal
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Vector3
from std_msgs.msg import Empty, String

from opossum_gcs.geometry import yaw_to_quaternion
from opossum_gcs.servo import PlatformServo, SERVO

WAIT, READY, ARMING, TAKEOFF, HOLD, RUNNING = 'wait', 'ready', 'arming', 'takeoff', 'hold', 'servo'
FLYING = (TAKEOFF, HOLD, RUNNING)
TELEMETRY_TIMEOUT = 1.0     # s without /<drone>/position before the drone counts as gone
STATUS_PERIOD = 0.5         # s between repeats of an unchanged status


class PlatformServoNode(Node):

    def __init__(self):
        super().__init__('platform_servo')

        p = self.declare_parameter
        self.drone = p('drone', 'drone_1').value
        rate_hz = p('rate_hz', 20.0).value
        self.arm_timeout = p('arm_timeout', 10.0).value
        self.takeoff_time = p('takeoff_time', 7.0).value
        self.hold_time = p('hold_time', 4.0).value
        self.hover_tolerance = p('hover_tolerance', 0.05).value
        self.stop_command = p('stop_command', 'COMMAND_ELAND').value
        self.servo_params = dict(
            hover_height=p('hover_height', 0.3).value,
            search_height=p('search_height', 0.6).value,
            max_xy_speed=p('max_xy_speed', 0.3).value,
            max_z_speed=p('max_z_speed', 0.15).value,
            align_tolerance=p('align_tolerance', 0.08).value,
            filter_tau=p('filter_tau', 0.3).value,
            jump_reset=p('jump_reset', 0.15).value,
            fresh_age=p('fresh_age', 0.5).value,
            lost_timeout=p('lost_timeout', 2.0).value,
        )

        self.servo = None           # a fresh PlatformServo for every flight
        self.position = None
        self.position_time = None
        self.yaw = None
        self.state = None
        self.hold_yaw = 0.0
        self.hold_point = None
        self.phase = WAIT
        self.phase_start = 0.0
        self.wait_reason = 'no telemetry'
        self.mode = None
        self.settled = False
        self.status = None
        self.status_time = 0.0

        d = self.drone
        self.create_subscription(Empty, f'/gcs/servo/{d}/takeoff', self.on_takeoff, 10)
        self.create_subscription(PoseStamped, f'/gcs/vision/{d}/platform', self.on_platform, 10)
        self.create_subscription(Vector3, f'/{d}/position', self.on_position, qos_profile_sensor_data)
        self.create_subscription(Vector3, f'/{d}/attitude', self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(String, f'/{d}/state', self.on_state, 10)
        self.command_pub = self.create_publisher(String, f'/gcs/{d}/command', 10)
        self.control_pub = self.create_publisher(PoseStamped, f'/gcs/{d}/control', 10)
        self.status_pub = self.create_publisher(String, f'/gcs/servo/{d}/status', 10)
        self.error_pub = self.create_publisher(Vector3, f'/gcs/servo/{d}/error', 10)
        self.target_pub = self.create_publisher(PoseStamped, f'/gcs/servo/{d}/target', 10)

        self.create_timer(1.0 / rate_hz, self.tick)
        self.get_logger().info(
            f'Servo {d} to {self.servo_params["hover_height"]:.2f} m above the platform centre. '
            f'Waiting for /gcs/servo/{d}/takeoff')

    # ---------------------------------------------------------------- inputs

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_takeoff(self, _msg):
        log = self.get_logger()
        if self.phase != READY:
            log.warn(f'Takeoff ignored: phase is "{self.phase}" ({self.status}), needs "ready"')
            return
        now = self.now()
        # The child is on the platform: its launch point is where to look.
        self.hold_yaw = self.yaw
        self.servo = PlatformServo(**self.servo_params)
        self.servo.start(self.position, now)
        self.hold_point = self.servo.setpoint.copy()
        self.mode = None
        self.settled = False
        n, e, u = self.position
        log.info(f'Takeoff: launch point N={n:.2f} E={e:.2f} U={u:.2f}, '
                 f'will hold {self.servo.search_height:.2f} m above it')
        self.send_command('COMMAND_ARM')
        self.set_phase(ARMING, now)

    def on_platform(self, msg):
        if self.servo is None:
            return
        p = msg.pose.position
        self.servo.add_fix((p.x, p.y, p.z), Time.from_msg(msg.header.stamp).nanoseconds * 1e-9)

    def on_position(self, msg):
        self.position = np.array([msg.x, msg.y, msg.z])
        self.position_time = self.now()

    def on_attitude(self, msg):
        self.yaw = msg.z

    def on_state(self, msg):
        self.state = msg.data

    # --------------------------------------------------------------- outputs

    def send_command(self, command, repeat=1):
        msg = String()
        msg.data = command
        for i in range(repeat):
            if i:
                time.sleep(0.1)
            self.command_pub.publish(msg)
        self.get_logger().info(f'Sent {command}')

    def pose_msg(self, point, yaw):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'{self.drone}/local'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in point)
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = yaw_to_quaternion(yaw)
        return msg

    def send_setpoint(self, sp):
        self.control_pub.publish(self.pose_msg(sp, self.hold_yaw))

    def publish_status(self, now):
        if self.phase == WAIT:
            status = f'wait: {self.wait_reason}'
        elif self.phase == RUNNING:
            if self.settled:
                status = 'servo: holding'
            elif self.servo.mode == SERVO:
                status = 'servo: tracking'
            else:
                status = 'servo: search'
        else:
            status = self.phase
        if status != self.status or now - self.status_time >= STATUS_PERIOD:
            self.status, self.status_time = status, now
            self.status_pub.publish(String(data=status))

    def stop(self):
        """Ctrl-C: land if flying, disarm if only armed."""
        if self.phase == ARMING:
            self.send_command('COMMAND_DISARM', repeat=3)
        elif self.phase in FLYING:
            self.send_command(self.stop_command, repeat=3)

    def set_phase(self, phase, now):
        self.phase, self.phase_start = phase, now
        self.publish_status(now)

    def end_flight(self, now, message, error=True):
        log = self.get_logger()
        (log.error if error else log.warn)(message)
        self.set_phase(WAIT, now)

    # ------------------------------------------------------------ main loop

    def tick(self):
        now = self.now()
        log = self.get_logger()

        if self.phase in (WAIT, READY):
            if self.position_time is None or self.yaw is None:
                self.wait_reason = 'no telemetry'
            elif now - self.position_time > TELEMETRY_TIMEOUT:
                self.wait_reason = 'telemetry lost'
            elif self.state != 'disarmed':
                self.wait_reason = f'drone is {self.state or "silent"}, needs disarmed'
            else:
                if self.phase == WAIT:
                    log.info(f'{self.drone} disarmed with telemetry: ready for takeoff')
                self.phase = READY
                self.publish_status(now)
                return
            if self.phase == READY:
                log.warn(f'Not ready: {self.wait_reason}')
            self.phase = WAIT
            log.info(f'Waiting: {self.wait_reason}', throttle_duration_sec=5.0)

        elif self.phase == ARMING:
            if self.state == 'armed':
                self.send_command('COMMAND_MISSION_START')
                self.set_phase(TAKEOFF, now)
            elif self.state in ('landing', 'killed'):
                self.end_flight(now, f'Arming stopped, drone state: {self.state}')
            elif now - self.phase_start > self.arm_timeout:
                self.send_command('COMMAND_DISARM', repeat=3)
                self.end_flight(now, 'ARM timeout, disarmed')

        elif self.phase == TAKEOFF:
            if self.state not in ('armed', 'mission'):   # e-landed or killed mid-climb
                self.end_flight(now, f'Takeoff stopped, drone state: {self.state}')
                return
            # The firmware climbs on its own first; stream the hold point so
            # it is used as soon as the firmware hands over.
            self.send_setpoint(self.hold_point)
            if now - self.phase_start > self.takeoff_time:
                if self.state != 'mission':     # MISSION_START was refused
                    self.send_command('COMMAND_DISARM', repeat=3)
                    self.end_flight(now, f'Takeoff failed, drone state: {self.state}')
                    return
                log.info(f'Takeoff done, holding over the launch point for {self.hold_time:.0f} s')
                self.set_phase(HOLD, now)

        elif self.phase == HOLD:
            if self.state != 'mission':
                self.end_flight(now, f'Drone left mission state: {self.state}', error=False)
                return
            if now - self.phase_start > self.hold_time:
                log.info('Hold done, starting the servo')
                self.set_phase(RUNNING, now)
                return
            self.send_setpoint(self.hold_point)
            self.publish_target()

        elif self.phase == RUNNING:
            if self.state != 'mission':
                self.end_flight(now, f'Drone left mission state: {self.state}', error=False)
                return
            self.send_setpoint(self.servo.update(now, self.position))
            self.publish_target()
            self.report(now)

        self.publish_status(now)

    def publish_target(self):
        target = self.servo.hover_point()
        if target is not None:
            self.target_pub.publish(self.pose_msg(target, self.hold_yaw))

    def report(self, now):
        log = self.get_logger()
        servo = self.servo
        if servo.mode != self.mode:
            if servo.mode == SERVO:
                log.info('Platform in view, servoing')
            elif self.mode == SERVO:
                log.warn('Platform lost, climbing to search height over its last position')
            else:
                log.info('Searching above the launch point')
            self.mode = servo.mode

        target = servo.hover_point()
        if target is None:
            return
        err = self.position - target
        msg = Vector3()
        msg.x, msg.y, msg.z = (float(v) for v in err)
        self.error_pub.publish(msg)

        settled = (servo.mode == SERVO and np.linalg.norm(err[:2]) < self.hover_tolerance
                   and abs(err[2]) < self.hover_tolerance)
        if settled != self.settled:
            self.settled = settled
            if settled:
                log.info(f'Holding {servo.hover_height:.2f} m above the platform centre')
        log.info(f'{servo.mode}: error N={err[0]:+.3f} E={err[1]:+.3f} U={err[2]:+.3f} '
                 f'fix age={servo.fix_age(now):.2f}s', throttle_duration_sec=1.0)


def main():
    # No rclpy signal handler: it would shut down the context on Ctrl-C before
    # the stop command is published.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PlatformServoNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # don't let a second Ctrl-C cut it short
        node.stop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
