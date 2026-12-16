#!/usr/bin/env python3
"""Simulated parent and child for the ball-search mission: run the coordinator and RViz
without hardware.

    ros2 launch opossum_rviz sim.launch.py      # sim + coordinator + viz + RViz

Child  (drone_<child_id>): mimics the ESP32 firmware (child/firmware/main/main.c)
       in:  /gcs/<child>/command, /gcs/<child>/control
       out: /<child>/state, /<child>/position, /<child>/attitude, /<child>/battery
Parent: mimics MAVROS on the Jetson
       in:  /mavros/setpoint_position/local, /mavros/set_mode, /mavros/cmd/arming,
            /mavros/cmd/command (force disarm = kill: the parent falls)
       out: /mavros/state, /mavros/local_position/pose
Air launch and landing on the parent: the child rides on the parent's platform (it moves with
       the parent while resting on it), can take off from it in the air, and can land back on it.
       The child's Up is a downward distance sensor: height above whatever is under it (the
       parent's platform while it is over the parent, else the ground), and PX4 holds that
       reading at the setpoint, so it jumps when the child slides off or onto the parent. While the child is
       over the parent, its camera "sees" the platform tags: /gcs/vision/<child>/platform, like
       child_vision. child_drift ([N, E] m, reached after 2 min of flight) shifts the child's
       reported position away from the truth, as its optical flow does.
       /mavros/extended_state carries PX4's landed state. parent_auto_disarm: false keeps the
       parent armed after it lands (PX4's COM_DISARM_LAND off), to try the coordinator's e-stop.
Ball:  a pink ball in the field. A drone "sees" it while it is inside that drone's camera
       footprint and publishes it on /gcs/vision/<drone>/ball, in the drone's own local
       frame (N, E, Up), like the vision node.

Sim world (internal): x forward into the field, y right, z up from the ground, origin where
the drones start. The drones face heading_deg (clockwise from North). Both simulated PX4s
are North-aligned, and the parent's EKF origin is offset by parent_origin, so the
coordinator's frame math gets exercised.

Controls:
    /sim/reset     std_msgs/Empty   both drones back on the ground, child on the platform
    /sim/new_ball  std_msgs/Empty   move the ball somewhere random in the field
    /sim/ball      geometry_msgs/PointStamped (out)  true ball, frame "mission" (x forward, y left, z up)
    /sim/events    std_msgs/String (out)             close calls and closest approach
"""

import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, PoseStamped, Vector3
from mavros_msgs.msg import ExtendedState, State
from mavros_msgs.srv import CommandBool, CommandLong, SetMode
from std_msgs.msg import Empty, Int8, String

from opossum_gcs.drone_utils import MissionFrame, enu_orientation, enu_to_local, heading_from_enu, local_to_enu
from opossum_gcs.geometry import quaternion_to_yaw, wrap_angle

FALL_SPEED = 3.0         # m/s, unpowered drop (simplified)
LAND_SPEED = 0.7         # m/s, PX4 MPC_LAND_SPEED
CLIMB_SPEED = 1.0        # m/s
YAW_RATE = math.radians(90.0)
FIRMWARE_TAKEOFF = 1.5   # m, MISSION_TAKEOFF_ALT_M in the firmware (child local Up: distance-sensor height)
PARENT_RADIUS = 0.25     # m: the child's distance sensor sees the parent (not the ground) within this
OFFBOARD_TIMEOUT = 0.5   # s, PX4 COM_OF_LOSS_T
BALL_RADIUS = 0.11
CLOSE_CALL = 0.5         # m, 3D distance between airborne drones that counts as a close call
STACKED = 0.3            # m: child within this of straight above the parent = launch or landing, not a close call
TAG_RANGE = (0.03, 1.6)  # m above the platform where child_vision gets a platform fix
TAG_VIEW = 0.45          # x height: how far off centre the platform may be and still be seen


class SimDrone:
    """Point-mass drone that flies like PX4 position control (speed-limited P control)."""

    def __init__(self, max_speed):
        self.max_speed = max_speed
        self.pos = [0.0, 0.0, 0.0]
        self.yaw = 0.0           # world: clockwise from forward
        self.motion = 'off'      # 'off' (motors stopped), 'track' (fly to target), 'land' (descend in place)
        self.target = None
        self.target_yaw = None

    def track(self, target, yaw=None):
        self.motion = 'track'
        self.target = list(target)
        if yaw is not None:
            self.target_yaw = yaw

    def step(self, dt, floor):
        x, y, z = self.pos

        if self.motion == 'off':
            z -= FALL_SPEED * dt

        elif self.motion == 'land':
            z -= LAND_SPEED * dt

        elif self.motion == 'track' and self.target is not None:
            vx, vy = self.target[0] - x, self.target[1] - y
            speed = math.hypot(vx, vy)
            if speed > self.max_speed:
                vx, vy = vx * self.max_speed / speed, vy * self.max_speed / speed
            vz = max(-CLIMB_SPEED, min(CLIMB_SPEED, self.target[2] - z))
            x, y, z = x + vx * dt, y + vy * dt, z + vz * dt

            if self.target_yaw is not None:
                error = wrap_angle(self.target_yaw - self.yaw)
                self.yaw = wrap_angle(self.yaw + max(-YAW_RATE * dt, min(YAW_RATE * dt, error)))

        self.pos = [x, y, max(floor, z)]

    def landed(self, floor):
        return self.pos[2] <= floor + 0.02


class SimNode(Node):

    def __init__(self):
        super().__init__('sim')

        p = self.declare_parameter
        self.child_name = f"drone_{p('child_id', 1).value}"
        self.parent_name = p('parent_name', 'drone_2').value
        mavros = p('parent_mavros', '/mavros').value.rstrip('/')
        self.heading = math.radians(p('heading_deg', 25.0).value)         # forward, clockwise from North
        self.parent_origin = list(p('parent_origin', [1.5, -2.0, 0.0]).value)   # parent EKF origin from start (N, E, Up)
        self.platform_height = p('platform_height', 0.2).value               # platform top above the ground
        self.ball_start = list(p('ball', [9.0, 3.6]).value)                  # forward, right (m)
        self.field = list(p('field', [0.0, 12.19, -6.1, 6.1]).value)         # forward_min, forward_max, right_min, right_max
        self.fov = math.radians(p('camera_half_fov_deg', 30.0).value)        # camera footprint radius = height * tan(fov)
        self.noise = p('detection_noise', 0.03).value
        self.drift = list(p('child_drift', [0.0, 0.0]).value)               # N, E (m) the child's position drifts
        self.auto_disarm = p('parent_auto_disarm', True).value
        max_speed = p('max_speed', 2.0).value
        rate = p('rate', 50.0).value

        self.child = SimDrone(max_speed)
        self.parent = SimDrone(max_speed)
        self.ball = list(self.ball_start)

        # Each drone's PX4 local frame (N, E, Up), seen from the sim world (which is the mission frame).
        on, oe, ou = self.parent_origin
        self.child_frame = MissionFrame((0.0, 0.0, -self.platform_height), self.heading)   # starts on the platform
        self.parent_frame = MissionFrame((-on, -oe, -ou), self.heading)                    # EKF origin offset

        c = self.child_name
        sensor = qos_profile_sensor_data

        # Child: ESP32 firmware interface
        self.child_state_pub = self.create_publisher(String, f'/{c}/state', 10)
        self.child_position_pub = self.create_publisher(Vector3, f'/{c}/position', sensor)
        self.child_attitude_pub = self.create_publisher(Vector3, f'/{c}/attitude', sensor)
        self.child_battery_pub = self.create_publisher(Int8, f'/{c}/battery', sensor)
        self.create_subscription(String, f'/gcs/{c}/command', self.on_child_command, 10)
        self.create_subscription(PoseStamped, f'/gcs/{c}/control', self.on_child_control, 10)

        # Parent: MAVROS interface
        self.parent_state_pub = self.create_publisher(State, f'{mavros}/state', 10)
        self.parent_extended_pub = self.create_publisher(ExtendedState, f'{mavros}/extended_state', 10)
        self.parent_pose_pub = self.create_publisher(PoseStamped, f'{mavros}/local_position/pose', sensor)
        self.create_subscription(PoseStamped, f'{mavros}/setpoint_position/local', self.on_parent_setpoint, 10)
        self.create_service(SetMode, f'{mavros}/set_mode', self.on_set_mode)
        self.create_service(CommandBool, f'{mavros}/cmd/arming', self.on_arming)
        self.create_service(CommandLong, f'{mavros}/cmd/command', self.on_command_long)

        # Camera detections, in each drone's local frame
        self.child_target_pub = self.create_publisher(PoseStamped, f'/gcs/vision/{c}/ball', 10)
        self.child_platform_pub = self.create_publisher(PoseStamped, f'/gcs/vision/{c}/platform', 10)
        self.parent_target_pub = self.create_publisher(PoseStamped, f'/gcs/vision/{self.parent_name}/ball', 10)

        # Sim controls and outputs
        self.ball_pub = self.create_publisher(PointStamped, '/sim/ball', 10)
        self.event_pub = self.create_publisher(String, '/sim/events', 10)
        self.create_subscription(Empty, '/sim/reset', lambda _: self.reset(), 10)
        self.create_subscription(Empty, '/sim/new_ball', lambda _: self.new_ball(), 10)

        self.reset()

        self.dt = 1.0 / rate
        self.tick_count = 0
        self.create_timer(self.dt, self.tick)
        self.create_timer(0.1, self.publish_detections)
        self.create_timer(0.05, self.publish_platform)
        self.create_timer(0.2, self.publish_parent_state)
        self.create_timer(1.0, self.publish_slow)

        self.get_logger().info(
            f'Sim: {self.child_name} (firmware) on {self.parent_name} (MAVROS at {mavros}), '
            f'facing {math.degrees(self.heading):.0f} deg, ball at {self.ball[0]:.1f} m forward, {self.ball[1]:.1f} m right')

    # ------------------------------------------------------------------ setup

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def reset(self):
        self.parent.pos = [0.0, 0.0, 0.0]
        self.parent.yaw = 0.0
        self.parent.motion = 'off'
        self.child.pos = [0.0, 0.0, self.platform_height]   # on the parent's platform
        self.child.yaw = 0.0
        self.child.motion = 'off'

        self.child_state = 'disarmed'
        self.child_home = None
        self.child_flight_time = 0.0
        self.child_setpoint = None
        self.mission_start = 0.0
        self.eland_start = 0.0

        self.parent_mode = 'POSCTL'
        self.parent_armed = False
        self.parent_setpoint = None
        self.parent_setpoint_time = -math.inf
        self.parent_landed_since = None

        self.closest = math.inf
        self.last_close_call = -math.inf
        self.publish_child_state()
        self.get_logger().info('Sim reset: both drones on the ground, child on the platform')

    def new_ball(self):
        x_min, x_max, y_min, y_max = self.field
        self.ball = [random.uniform(x_min + 1.0, x_max - 0.5), random.uniform(y_min + 0.5, y_max - 0.5)]
        self.get_logger().info(f'Ball moved to {self.ball[0]:.1f} m forward, {self.ball[1]:.1f} m right')

    # Resting on the platform (motors off): it goes wherever the parent goes.
    def child_aboard(self):
        top = self.parent.pos[2] + self.platform_height
        over = math.hypot(self.child.pos[0] - self.parent.pos[0], self.child.pos[1] - self.parent.pos[1]) < 0.15
        return self.child.motion == 'off' and over and abs(self.child.pos[2] - top) < 0.03

    # What the child's downward distance sensor sees under (x, y, z): the parent's platform top or the ground.
    def surface(self, pos):
        top = self.parent.pos[2] + self.platform_height
        over = math.hypot(pos[0] - self.parent.pos[0], pos[1] - self.parent.pos[1]) < PARENT_RADIUS
        return top if over and pos[2] >= top - 0.05 else 0.0

    # The child's reported position: the truth plus its drift; Up from the distance sensor.
    def child_reported(self):
        k = min(1.0, self.child_flight_time / 120.0)
        n, e, _ = self.child_frame.to_local(self.child.pos)
        return n + k * self.drift[0], e + k * self.drift[1], self.child.pos[2] - self.surface(self.child.pos)

    # The child rests on the platform when it is over the parent, otherwise on the ground.
    def child_floor(self):
        top = self.parent.pos[2] + self.platform_height
        over = math.hypot(self.child.pos[0] - self.parent.pos[0], self.child.pos[1] - self.parent.pos[1]) < 0.15
        return top if over and self.child.pos[2] >= top - 0.05 else 0.0

    # ------------------------------------------------------- child firmware

    def set_child_state(self, state):
        if state != self.child_state:
            self.child_state = state
            self.get_logger().info(f'{self.child_name}: {state}')
        self.publish_child_state()

    def publish_child_state(self):
        if hasattr(self, 'child_state_pub'):
            self.child_state_pub.publish(String(data=self.child_state))

    def on_child_command(self, msg):
        command = msg.data.strip()

        if command == 'COMMAND_ARM':
            if self.child_state in ('disarmed', 'armed'):
                self.child_home = list(self.child.pos)
                self.set_child_state('armed')

        elif command == 'COMMAND_DISARM':
            if self.child.landed(self.child_floor()) or self.child_state == 'killed':
                self.child.motion = 'off'
                self.set_child_state('disarmed')

        elif command == 'COMMAND_MISSION_START':
            if self.child_state == 'armed':
                self.mission_start = self.now()
                self.child_setpoint = None       # firmware clears stale setpoints
                self.set_child_state('mission')
            else:
                self.get_logger().warn(f'{self.child_name}: mission blocked in state {self.child_state}')

        elif command == 'COMMAND_ELAND':
            self.eland_start = self.now()
            if self.child.motion != 'off':
                self.child.motion = 'land'
            self.set_child_state('landing')

        elif command == 'COMMAND_KILL':
            self.child.motion = 'off'
            self.set_child_state('killed')

        else:
            self.get_logger().warn(f'{self.child_name}: {command} is not simulated')

    def on_child_control(self, msg):
        q = msg.pose.orientation
        p = msg.pose.position
        # The firmware flies to the setpoint in its own (drifted) frame; Up is a distance-sensor height.
        n, e, _ = self.child_reported()
        tn, te, _ = self.child_frame.to_local(self.child.pos)
        x, y, _ = self.child_frame.to_mission((p.x - (n - tn), p.y - (e - te), 0.0))
        self.child_setpoint = ((x, y, p.z), wrap_angle(quaternion_to_yaw(q.x, q.y, q.z, q.w) - self.heading))

    def child_tick(self, now):
        if self.child_state == 'mission':
            t = now - self.mission_start
            home = self.child_home or self.child.pos
            below = self.surface(self.child.pos)     # PX4 holds the distance-sensor reading at the setpoint

            if t < 1.5:          # setpoint stream, offboard switch, arm
                pass
            elif t < 6.5 or self.child_setpoint is None:   # firmware's own climb, then hover until setpoints arrive
                self.child.track([home[0], home[1], below + FIRMWARE_TAKEOFF])
            else:
                (x, y, up), yaw = self.child_setpoint
                self.child.track([x, y, below + up], yaw)

        elif self.child_state == 'landing':
            if self.child.motion == 'track':
                self.child.motion = 'land'
            # The firmware reports disarmed 5 s after ELAND, even if PX4 is still landing.
            if now - self.eland_start >= 5.0:
                self.set_child_state('disarmed')

        if self.child.motion == 'land' and self.child.landed(self.child_floor()):
            self.child.motion = 'off'

    # --------------------------------------------------------- parent MAVROS

    def on_parent_setpoint(self, msg):
        p = msg.pose.position
        target = list(self.parent_frame.to_mission(enu_to_local(p.x, p.y, p.z)))
        self.parent_setpoint = (target, wrap_angle(heading_from_enu(msg.pose.orientation) - self.heading))
        self.parent_setpoint_time = self.now()

    def streaming(self):
        return self.now() - self.parent_setpoint_time <= OFFBOARD_TIMEOUT

    def on_set_mode(self, request, response):
        mode = request.custom_mode
        response.mode_sent = True

        if mode == 'OFFBOARD' and not self.streaming():
            self.get_logger().warn(f'{self.parent_name}: OFFBOARD rejected, no setpoint stream')
        elif mode != self.parent_mode:
            self.set_parent_mode(mode)

        return response

    def on_arming(self, request, response):
        landed = self.parent.landed(0.0)

        if request.value and not self.parent_armed:
            response.success = landed and (self.parent_mode != 'OFFBOARD' or self.streaming())
            if response.success:
                self.parent_armed = True
                self.get_logger().info(f'{self.parent_name}: armed in {self.parent_mode}')
        elif not request.value and self.parent_armed:
            response.success = landed
            if landed:
                self.disarm_parent()
        else:
            response.success = True

        response.result = 0 if response.success else 1
        return response

    # MAV_CMD_COMPONENT_ARM_DISARM with param2 = 21196 disarms even in flight: the kill.
    def on_command_long(self, request, response):
        if request.command == 400 and request.param1 == 0.0 and int(request.param2) == 21196:
            if self.parent_armed:
                self.get_logger().warn(f'{self.parent_name}: KILLED (force disarm), motors off')
                self.disarm_parent()
            response.success, response.result = True, 0      # MAV_RESULT_ACCEPTED
        else:
            response.success, response.result = False, 3     # MAV_RESULT_UNSUPPORTED
        return response

    def set_parent_mode(self, mode):
        self.parent_mode = mode
        self.get_logger().info(f'{self.parent_name}: mode {mode}')
        if mode in ('AUTO.LOITER', 'POSCTL') and not self.parent.landed(0.0):
            self.parent.track(self.parent.pos)        # hold where it is
        self.publish_parent_state()

    def disarm_parent(self):
        self.parent_armed = False
        self.parent.motion = 'off'
        self.get_logger().info(f'{self.parent_name}: disarmed')
        self.publish_parent_state()

    def parent_tick(self, now):
        if not self.parent_armed:
            self.parent.motion = 'off'
            return

        if self.parent_mode == 'OFFBOARD':
            if not self.streaming():
                self.get_logger().warn(f'{self.parent_name}: offboard setpoints lost, failsafe to AUTO.LOITER')
                self.set_parent_mode('AUTO.LOITER')
            elif self.parent_setpoint is not None:
                target, yaw = self.parent_setpoint
                self.parent.track(target, yaw)

        elif self.parent_mode == 'AUTO.LAND':
            self.parent.motion = 'land'

        # PX4 disarms on its own shortly after landing.
        if self.parent.landed(0.0) and self.parent.motion != 'track':
            if self.parent_landed_since is None:
                self.parent_landed_since = now
            elif now - self.parent_landed_since >= 1.0 and self.parent_mode == 'AUTO.LAND' and self.auto_disarm:
                self.disarm_parent()
        else:
            self.parent_landed_since = None

    def publish_parent_state(self):
        msg = State()
        msg.connected = True
        msg.armed = self.parent_armed
        msg.guided = self.parent_mode == 'OFFBOARD'
        msg.mode = self.parent_mode
        msg.system_status = 4 if self.parent_armed else 3     # MAV_STATE_ACTIVE / STANDBY
        self.parent_state_pub.publish(msg)

        ext = ExtendedState()
        ext.landed_state = (ExtendedState.LANDED_STATE_ON_GROUND if self.parent.landed(0.0)
                            else ExtendedState.LANDED_STATE_IN_AIR)
        self.parent_extended_pub.publish(ext)

    # -------------------------------------------------------------- the loop

    def tick(self):
        now = self.now()
        self.child_tick(now)
        self.parent_tick(now)
        aboard = self.child_aboard()
        before = list(self.parent.pos)
        self.parent.step(self.dt, 0.0)
        if aboard:
            self.child.pos[0] += self.parent.pos[0] - before[0]
            self.child.pos[1] += self.parent.pos[1] - before[1]
        if self.child.motion != 'off':
            self.child_flight_time += self.dt
        self.child.step(self.dt, self.child_floor())
        self.watch_separation(now)

        self.tick_count += 1
        if self.tick_count % 2 == 0:
            self.publish_positions()

    def watch_separation(self, now):
        parent_up = not self.parent.landed(0.0)
        child_up = not self.child.landed(self.child_floor())
        if not (parent_up and child_up):
            if self.closest < math.inf and not parent_up and not child_up:
                self.event(f'Both drones down. Closest approach in flight: {self.closest:.2f} m')
                self.closest = math.inf
            return
        gap = math.dist(self.parent.pos, self.child.pos)
        stacked = (math.hypot(self.child.pos[0] - self.parent.pos[0], self.child.pos[1] - self.parent.pos[1]) < STACKED
                   and self.child.pos[2] > self.parent.pos[2])
        if stacked:          # taking off from or landing on the platform: meant to be close
            return
        self.closest = min(self.closest, gap)
        if gap < CLOSE_CALL and now - self.last_close_call > 1.0:
            self.last_close_call = now
            self.event(f'CLOSE CALL: drones {gap:.2f} m apart')

    def event(self, text):
        self.get_logger().warn(text)
        self.event_pub.publish(String(data=text))

    def publish_positions(self):
        n, e, u = self.child_reported()
        self.child_position_pub.publish(Vector3(x=n, y=e, z=u))

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        p = msg.pose.position
        p.x, p.y, p.z = local_to_enu(*self.parent_frame.to_local(self.parent.pos))
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = enu_orientation(self.parent.yaw + self.heading)
        self.parent_pose_pub.publish(msg)

        if self.tick_count % 10 == 0:
            yaw_ned = wrap_angle(self.child.yaw + self.heading)
            self.child_attitude_pub.publish(Vector3(x=0.0, y=0.0, z=yaw_ned))

    def publish_slow(self):
        self.publish_child_state()
        self.child_battery_pub.publish(Int8(data=87))

        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'mission'                 # x forward, y left, z up
        msg.point.x, msg.point.y, msg.point.z = self.ball[0], -self.ball[1], BALL_RADIUS
        self.ball_pub.publish(msg)

    # A drone sees the ball while it is inside its camera footprint.
    def publish_detections(self):
        for drone, frame, pub, name in (
                (self.child, self.child_frame, self.child_target_pub, self.child_name),
                (self.parent, self.parent_frame, self.parent_target_pub, self.parent_name)):
            height = drone.pos[2] - BALL_RADIUS
            if height < 0.3:
                continue
            if math.hypot(self.ball[0] - drone.pos[0], self.ball[1] - drone.pos[1]) > height * math.tan(self.fov):
                continue
            seen = [self.ball[0] + random.gauss(0.0, self.noise), self.ball[1] + random.gauss(0.0, self.noise), BALL_RADIUS]
            n, e, u = frame.to_local(seen)
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = f'{name}/local'
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = n, e, u
            msg.pose.orientation.w = 1.0
            pub.publish(msg)


    # child_vision's platform fix: the platform centre, from the camera, in the child's (drifted) frame.
    def publish_platform(self):
        top = self.parent.pos[2] + self.platform_height
        height = self.child.pos[2] - top
        if not TAG_RANGE[0] <= height <= TAG_RANGE[1]:
            return
        dx, dy = self.parent.pos[0] - self.child.pos[0], self.parent.pos[1] - self.child.pos[1]
        if math.hypot(dx, dy) > TAG_VIEW * max(height, 0.1):
            return
        n, e, u = self.child_reported()
        tn, te, tu = self.child_frame.to_local(self.child.pos)
        pn, pe, pu = self.child_frame.to_local([self.parent.pos[0] + random.gauss(0.0, 0.005),
                                                self.parent.pos[1] + random.gauss(0.0, 0.005), top])
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'{self.child_name}/local'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pn + n - tn, pe + e - te, pu
        msg.pose.orientation.w = 1.0
        self.child_platform_pub.publish(msg)


def main():
    rclpy.init()
    node = SimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
