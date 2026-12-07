#!/usr/bin/env python3
"""RViz view of the child, the parent and the ball-search mission.

The child is drawn in the "map" frame: the child's PX4 local frame made
right-handed for RViz as South-East-Up, the same as
reciever/drone_pose_visualizer (x = -North, y = East, z = Up, yaw -> 180 deg - yaw).
North-East-Up itself is left-handed, so RViz would show it mirrored. A
compass at the origin marks N and E.

The mission comes from the coordinator (/coordinator/mission, JSON) and is drawn
in the "mission" frame: origin on the ground where the drones started, x forward
into the field, y left, z up. The coordinator gives that frame's place in the
child's local frame, so both layers line up.

Subscribes
    /<drone>/position, /<drone>/attitude, /<drone>/state, /<drone>/battery
    /gcs/<drone>/control          PoseStamped  setpoint sent to the drone
    /gcs/vision/<drone>/platform  PoseStamped  raw platform fixes
    /gcs/vision/<drone>/target    PoseStamped  task marker
    /gcs/vision/<drone>/ball      PoseStamped  ball detection (green dot; faded once stale)
    /coordinator/mission          String       mission JSON from the coordinator
    /sim/ball                     PointStamped true ball position (simulation only)
Publishes
    TF map -> <drone>/base_link   body pose, x forward, y left, z up
    TF map -> mission             mission frame
    TF mission -> <parent>/base_link
    /gcs/viz/<drone>/markers      MarkerArray  drone, setpoint, platform, task marker,
                                               ball detection, label, compass
    /gcs/viz/<drone>/path         Path         recent flight path
    /gcs/viz/mission/markers      MarkerArray  field, plans, routes, parent, camera footprints,
                                               ball, meeting point, separation, phase
"""

import json
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point, PointStamped, PoseStamped, TransformStamped, Vector3
from nav_msgs.msg import Path
from std_msgs.msg import ColorRGBA, Int8, String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from opossum_gcs.geometry import quaternion_to_yaw

STATE_COLOURS = {
    'disarmed': (0.7, 0.7, 0.7),
    'armed': (1.0, 0.85, 0.2),
    'mission': (0.3, 0.9, 0.3),
    'returning_home': (0.3, 0.8, 1.0),
    'landing': (1.0, 0.55, 0.1),
    'killed': (1.0, 0.2, 0.2),
}

# Mission layer colours
CHILD_COLOUR = (0.2, 0.8, 1.0)
PARENT_COLOUR = (1.0, 0.6, 0.15)
BALL_COLOUR = (1.0, 0.35, 0.75)
MEET_COLOUR = (1.0, 0.9, 0.2)
DETECTION_COLOUR = (0.1, 1.0, 0.2)     # green dot where the child's camera sees the ball
DETECTION_SIZE = 0.3                   # m, a bit bigger than the ball so it shows at field scale
MISSION_FRAME = 'mission'


def to_map(n, e, u):
    """North, East, Up -> South, East, Up."""
    return -n, e, u


def map_yaw(ned_yaw):
    """PX4 yaw (0 = North, clockwise) -> yaw about Up in the South-East-Up map."""
    return math.pi - ned_yaw


def flu(p):
    """Mission point (forward, right, up) -> the RViz mission frame (forward, left, up)."""
    return point(p[0], -p[1], p[2])


def quaternion_from_rpy(roll, pitch, yaw):
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def colour(rgb, a=1.0):
    return ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(a))


def point(x, y, z):
    return Point(x=float(x), y=float(y), z=float(z))


class Fix:
    """Last pose received on a PoseStamped topic, converted to the map frame."""

    def __init__(self):
        self.xyz = None
        self.yaw = 0.0
        self.time = None

    def update(self, msg, now):
        p = msg.pose.position
        o = msg.pose.orientation
        self.xyz = to_map(p.x, p.y, p.z)
        self.yaw = map_yaw(quaternion_to_yaw(o.x, o.y, o.z, o.w))
        self.time = now

    def age(self, now):
        return math.inf if self.time is None else now - self.time


class VizNode(Node):

    def __init__(self):
        super().__init__('viz')

        p = self.declare_parameter
        self.drone = p('drone', 'drone_1').value
        self.frame = p('frame', 'map').value
        self.drone_size = p('drone_size', 0.2).value            # motor to motor, diagonal
        self.platform_size = p('platform_size', 0.135).value      # plate width
        self.fresh_age = p('fresh_age', 0.5).value              # fixes older than this are grey
        self.path_length = p('path_length', 3000).value         # poses kept in the flight path
        self.parent = p('parent_name', 'drone_2').value
        self.parent_size = p('parent_size', 0.45).value          # motor to motor, diagonal
        self.fov = math.radians(p('camera_half_fov_deg', 30.0).value)   # footprint radius = height * tan(fov)
        self.base_frame = f'{self.drone}/base_link'
        self.parent_frame = f'{self.parent}/base_link'

        self.position = None
        self.position_time = None
        self.attitude = None
        self.state = None
        self.battery = None
        self.setpoint = Fix()
        self.platform = Fix()
        self.task = Fix()
        self.ball = Fix()
        self.path = Path()
        self.path.header.frame_id = self.frame

        self.mission = None
        self.mission_time = None
        self.sim_ball = None
        self.parent_trail = deque(maxlen=self.path_length)
        self.mission_ids = set()

        d = self.drone
        sensor = qos_profile_sensor_data
        self.create_subscription(Vector3, f'/{d}/position', self.on_position, sensor)
        self.create_subscription(Vector3, f'/{d}/attitude', self.on_attitude, sensor)
        self.create_subscription(String, f'/{d}/state', self.on_state, sensor)
        self.create_subscription(Int8, f'/{d}/battery', self.on_battery, sensor)
        self.create_subscription(PoseStamped, f'/gcs/{d}/control',
                                 lambda m: self.setpoint.update(m, self.now()), 10)
        self.create_subscription(PoseStamped, f'/gcs/vision/{d}/platform', self.on_platform, 10)
        self.create_subscription(PoseStamped, f'/gcs/vision/{d}/target',
                                 lambda m: self.task.update(m, self.now()), 10)
        self.create_subscription(PoseStamped, f'/gcs/vision/{d}/ball',
                                 lambda m: self.ball.update(m, self.now()), 10)
        self.create_subscription(String, '/coordinator/mission', self.on_mission, 10)
        self.create_subscription(PointStamped, '/sim/ball', self.on_sim_ball, 10)

        self.tf = TransformBroadcaster(self)
        self.marker_pub = self.create_publisher(MarkerArray, f'/gcs/viz/{d}/markers', 10)
        self.path_pub = self.create_publisher(Path, f'/gcs/viz/{d}/path', 10)
        self.mission_pub = self.create_publisher(MarkerArray, '/gcs/viz/mission/markers', 10)

        self.create_timer(0.05, self.publish_tf)
        self.create_timer(0.1, self.publish_markers)
        self.create_timer(0.1, self.publish_mission_markers)
        self.create_timer(0.2, self.publish_path)
        self.get_logger().info(f'Drawing {d} in "{self.frame}" (South-East-Up) and the mission in "{MISSION_FRAME}"')

    # ---------------------------------------------------------------- inputs

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_position(self, msg):
        self.position = to_map(msg.x, msg.y, msg.z)
        self.position_time = self.now()
        last = self.path.poses[-1].pose.position if self.path.poses else None
        if last is None or math.dist((last.x, last.y, last.z), self.position) > 0.01:
            pose = PoseStamped()
            pose.header.frame_id = self.frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position = point(*self.position)
            pose.pose.orientation.w = 1.0
            self.path.poses.append(pose)
            del self.path.poses[:-self.path_length]

    def on_attitude(self, msg):
        self.attitude = (msg.x, msg.y, msg.z)

    def on_state(self, msg):
        self.state = msg.data

    def on_battery(self, msg):
        self.battery = msg.data

    def on_platform(self, msg):
        self.platform.update(msg, self.now())

    def on_mission(self, msg):
        try:
            self.mission = json.loads(msg.data)
        except ValueError as error:
            self.get_logger().warn(f'Bad mission JSON: {error}', throttle_duration_sec=5.0)
            return
        self.mission_time = self.now()

        # Parent flight trail, in the mission frame
        position = self.mission['parent']['position']
        if position[2] > 0.05 and (not self.parent_trail or math.dist(self.parent_trail[-1], position) > 0.02):
            self.parent_trail.append(position)

    def on_sim_ball(self, msg):
        self.sim_ball = (msg.point.x, msg.point.y, msg.point.z)   # already forward, left, up

    # --------------------------------------------------------------- outputs

    def publish_tf(self):
        stamp = self.get_clock().now().to_msg()
        transforms = []

        if self.position is not None and self.attitude is not None:
            roll, pitch, yaw = self.attitude
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
                (float(v) for v in self.position)
            q = quaternion_from_rpy(roll, -pitch, map_yaw(yaw))    # FRD -> FLU
            r = t.transform.rotation
            r.x, r.y, r.z, r.w = q
            transforms.append(t)

        transforms += self.mission_transforms(stamp)

        if transforms:
            self.tf.sendTransform(transforms)

    def mission_transforms(self, stamp):
        m = self.mission

        # map -> mission: the mission origin given in the child's local frame (N, E, Up).
        # RViz uses "mission" as its fixed frame, so it is always published: until the
        # coordinator runs, it sits at the child's origin facing North.
        frame = TransformStamped()
        frame.header.stamp = stamp
        frame.header.frame_id = self.frame
        frame.child_frame_id = MISSION_FRAME
        n, e, u = m['origin'] if m is not None else (0.0, 0.0, 0.0)
        x, y, z = to_map(n, e, u)
        frame.transform.translation.x, frame.transform.translation.y, frame.transform.translation.z = x, y, z
        r = frame.transform.rotation
        r.x, r.y, r.z, r.w = quaternion_from_rpy(0.0, 0.0, map_yaw(m['heading'] if m is not None else 0.0))

        if m is None:
            return [frame]

        # mission -> parent body (yaw given clockwise from forward)
        parent = TransformStamped()
        parent.header.stamp = stamp
        parent.header.frame_id = MISSION_FRAME
        parent.child_frame_id = self.parent_frame
        px, py, pz = m['parent']['position']
        parent.transform.translation.x, parent.transform.translation.y, parent.transform.translation.z = px, -py, pz
        r = parent.transform.rotation
        r.x, r.y, r.z, r.w = quaternion_from_rpy(0.0, 0.0, -m['parent']['yaw'])

        return [frame, parent]

    def publish_path(self):
        if self.path.poses:
            self.path.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(self.path)

    def marker(self, ns, mid, mtype, frame=None):
        m = Marker()
        m.header.frame_id = frame or self.frame
        m.header.stamp = TimeMsg()      # zero: use the latest transform
        m.ns, m.id, m.type = ns, mid, mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.frame_locked = frame is not None
        return m

    def delete(self, ns, mid, frame=None):
        m = Marker()
        m.header.frame_id = frame or self.frame
        m.ns, m.id, m.action = ns, mid, Marker.DELETE
        return m

    def text(self, ns, mid, xyz, text, size, rgb, frame=None):
        # No spaces: RViz text markers misplace and drop space-separated words.
        m = self.marker(ns, mid, Marker.TEXT_VIEW_FACING, frame)
        m.pose.position = xyz
        m.scale.z = size
        m.text = text
        m.color = colour(rgb)
        return m

    def publish_markers(self):
        now = self.now()
        out = MarkerArray()
        out.markers += self.compass_markers()
        out.markers += self.drone_markers(now)
        out.markers += self.setpoint_markers(now)
        out.markers += self.platform_markers(now)
        out.markers += self.task_markers(now)
        out.markers += self.ball_markers(now)
        self.marker_pub.publish(out)

    def compass_markers(self):
        out = []
        for i, (label, dx, dy) in enumerate((('N', -1.0, 0.0), ('E', 0.0, 1.0))):
            arrow = self.marker('compass', i, Marker.ARROW)
            arrow.points = [point(0, 0, 0), point(0.4 * dx, 0.4 * dy, 0)]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.015, 0.035, 0.05
            arrow.color = colour((0.85, 0.85, 0.85), 0.8)
            out += [arrow, self.text('compass', 10 + i, point(0.48 * dx, 0.48 * dy, 0.0),
                                     label, 0.08, (0.9, 0.9, 0.9))]
        return out

    def quad_markers(self, ns, base_frame, size):
        """Arms, rotors and nose of a quad drawn in its body frame (x forward, y left, z up)."""
        out = []
        r = size / 2.0
        width = 0.075 * size
        body = (0.25, 0.25, 0.28)
        for i, angle in enumerate((math.pi / 4, -math.pi / 4)):
            arm = self.marker(ns, i, Marker.CUBE, base_frame)
            o = arm.pose.orientation
            o.x, o.y, o.z, o.w = quaternion_from_rpy(0.0, 0.0, angle)
            arm.scale.x, arm.scale.y, arm.scale.z = size, width, 0.05 * size
            arm.color = colour(body)
            out.append(arm)
        # Rotors: front pair orange so the heading reads at a glance
        for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
            rotor = self.marker(ns, 2 + i, Marker.CYLINDER, base_frame)
            rotor.pose.position = point(sx * r * math.sqrt(0.5), sy * r * math.sqrt(0.5), 0.05 * size)
            rotor.scale.x = rotor.scale.y = 0.45 * size
            rotor.scale.z = 0.02 * size
            rotor.color = colour((1.0, 0.5, 0.1) if sx > 0 else (0.6, 0.6, 0.65), 0.6)
            out.append(rotor)
        nose = self.marker(ns, 6, Marker.ARROW, base_frame)
        nose.points = [point(0, 0, 0.06 * size), point(0.6 * size, 0, 0.06 * size)]
        nose.scale.x, nose.scale.y, nose.scale.z = 0.06 * size, 0.15 * size, 0.2 * size
        nose.color = colour((1.0, 0.25, 0.2))
        out.append(nose)
        return out

    def drone_markers(self, now):
        if self.position is None or self.attitude is None:
            return []
        out = self.quad_markers('drone', self.base_frame, self.drone_size)

        # Label above the drone
        x, y, z = self.position
        lines = [f'{self.drone}:{(self.state or "?").upper()}', f'U={z:.2f}m']
        if self.battery is not None and self.battery >= 0:
            lines[-1] += f',batt={self.battery}%'
        if now - self.position_time > 1.0:
            lines.append(f'NO_TELEMETRY_{now - self.position_time:.0f}s')
        out.append(self.text('label', 0, point(x, y, z + 0.2), '\n'.join(lines), 0.05,
                             STATE_COLOURS.get(self.state, (1.0, 1.0, 1.0))))
        return out

    def setpoint_markers(self, now):
        if self.setpoint.age(now) > 1.0:
            return [self.delete('setpoint', 0), self.delete('setpoint', 1)]
        yellow = (1.0, 0.9, 0.1)
        sphere = self.marker('setpoint', 0, Marker.SPHERE)
        sphere.pose.position = point(*self.setpoint.xyz)
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.04
        sphere.color = colour(yellow)
        line = self.marker('setpoint', 1, Marker.LINE_LIST)
        line.scale.x = 0.006
        line.color = colour(yellow, 0.7)
        if self.position is not None:
            line.points = [point(*self.position), point(*self.setpoint.xyz)]
        return [sphere, line]

    def platform_markers(self, now):
        if self.platform.xyz is None:
            return []
        fresh = self.platform.age(now) < self.fresh_age
        alpha = 1.0 if fresh else 0.35
        x, y, z = self.platform.xyz
        c, s = math.cos(self.platform.yaw), math.sin(self.platform.yaw)
        q = quaternion_from_rpy(0.0, 0.0, self.platform.yaw)

        half = 0.5 * self.platform_size
        plate = self.marker('platform', 0, Marker.CUBE)
        plate.pose.position = point(x, y, z - 0.003)
        o = plate.pose.orientation
        o.x, o.y, o.z, o.w = q
        plate.scale.x = plate.scale.y = 2.0 * half
        plate.scale.z = 0.004
        plate.color = colour((0.2, 0.75, 0.3) if fresh else (0.5, 0.5, 0.5), 0.8 * alpha)

        fwd = self.marker('platform', 1, Marker.ARROW)
        fwd.points = [point(x, y, z + 0.004), point(x + half * 1.6 * c, y + half * 1.6 * s, z + 0.004)]
        fwd.scale.x, fwd.scale.y, fwd.scale.z = 0.008, 0.02, 0.025
        fwd.color = colour((1.0, 0.25, 0.2), alpha)
        return [plate, fwd]

    def task_markers(self, now):
        if self.task.xyz is None:
            return []
        fresh = self.task.age(now) < self.fresh_age
        m = self.marker('task', 0, Marker.CUBE)
        m.pose.position = point(*self.task.xyz)
        m.scale.x = m.scale.y = 0.05
        m.scale.z = 0.003
        m.color = colour((1.0, 0.3, 0.9), 1.0 if fresh else 0.35)
        return [m]

    def ball_markers(self, now):
        """Green dot where the child's camera sees the ball: solid while detections keep
        coming, faded (last seen) once they stop."""
        if self.ball.xyz is None:
            return []
        fresh = self.ball.age(now) < self.fresh_age
        m = self.marker('ball_detection', 0, Marker.SPHERE)
        m.pose.position = point(*self.ball.xyz)
        m.scale.x = m.scale.y = m.scale.z = DETECTION_SIZE
        m.color = colour(DETECTION_COLOUR, 1.0 if fresh else 0.3)
        return [m]

    # ---------------------------------------------------------- mission layer

    def publish_mission_markers(self):
        markers = self.mission_markers(self.now())

        # Delete whatever was drawn last time and is gone now (ball, meeting point, ...).
        ids = {(m.ns, m.id) for m in markers}
        markers += [self.delete(ns, mid, MISSION_FRAME) for ns, mid in self.mission_ids - ids]
        self.mission_ids = ids

        out = MarkerArray()
        out.markers = markers
        self.mission_pub.publish(out)

    def mission_markers(self, now):
        m = self.mission
        if m is None:
            return []
        f = MISSION_FRAME
        out = []
        x0, x1, y0, y1 = m['field']
        middle_x, middle_y = (x0 + x1) / 2.0, (y0 + y1) / 2.0

        # Search field: ground patch and border
        ground = self.marker('field', 0, Marker.CUBE, f)
        ground.pose.position = flu((middle_x, middle_y, -0.01))
        ground.scale.x, ground.scale.y, ground.scale.z = x1 - x0, y1 - y0, 0.01
        ground.color = colour((0.25, 0.45, 0.25), 0.35)
        border = self.marker('field', 1, Marker.LINE_STRIP, f)
        border.points = [flu((x, y, 0.01)) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))]
        border.scale.x = 0.04
        border.color = colour((0.9, 0.9, 0.9), 0.8)
        out += [ground, border,
                self.text('field', 2, flu((x0 + 0.6, y0 - 1.6, 0.2)), 'SEARCH_AREA_40x40ft', 0.35, (0.9, 0.9, 0.9), f)]

        # The middle strip the search lanes never enter
        strip = self.marker('field', 3, Marker.CUBE, f)
        strip.pose.position = flu((middle_x, middle_y, 0.0))
        strip.scale.x, strip.scale.y, strip.scale.z = x1 - x0, m['lane_gap'], 0.005
        strip.color = colour((1.0, 0.25, 0.25), 0.18)
        out += [strip, self.text('field', 4, flu((x1 - 1.0, middle_y, 0.25)), 'KEEP_APART', 0.35, (1.0, 0.5, 0.5), f)]

        start = self.marker('field', 5, Marker.CYLINDER, f)
        start.pose.position = flu((0.0, 0.0, 0.005))
        start.scale.x = start.scale.y = 0.6
        start.scale.z = 0.005
        start.color = colour((0.9, 0.9, 0.9), 0.4)
        out += [start, self.text('field', 6, flu((-0.7, 0.0, 0.2)), 'START', 0.35, (0.9, 0.9, 0.9), f)]

        # Each drone: full plan (faint), remaining route (bright), camera footprint
        for i, (name, rgb) in enumerate((('child', CHILD_COLOUR), ('parent', PARENT_COLOUR))):
            drone = m[name]
            ns = f'{name}_route'
            plan = self.marker(ns, 0, Marker.LINE_STRIP, f)
            plan.points = [flu(p) for p in drone['plan']]
            plan.scale.x = 0.03
            plan.color = colour(rgb, 0.25)
            out.append(plan)

            if drone['route']:
                route = self.marker(ns, 1, Marker.LINE_STRIP, f)
                route.points = [flu(drone['position'])] + [flu(p) for p in drone['route']]
                route.scale.x = 0.06
                route.color = colour(rgb, 0.9)
                waypoints = self.marker(ns, 2, Marker.SPHERE_LIST, f)
                waypoints.points = [flu(p) for p in drone['route']]
                waypoints.scale.x = waypoints.scale.y = waypoints.scale.z = 0.14
                waypoints.color = colour(rgb, 0.9)
                out += [route, waypoints]

            x, y, z = drone['position']
            if z > 0.3:
                footprint = self.marker(ns, 3, Marker.CYLINDER, f)
                footprint.pose.position = flu((x, y, 0.02))
                footprint.scale.x = footprint.scale.y = 2.0 * z * math.tan(self.fov)
                footprint.scale.z = 0.01
                footprint.color = colour(rgb, 0.22 if drone['searching'] else 0.1)
                out.append(footprint)

        # Parent: body, setpoint, label, trail
        parent = m['parent']
        px, py, pz = parent['position']
        out += self.quad_markers('parent', self.parent_frame, self.parent_size)
        if parent['setpoint'] is not None:
            setpoint = self.marker('parent_setpoint', 0, Marker.SPHERE, f)
            setpoint.pose.position = flu(parent['setpoint'])
            setpoint.scale.x = setpoint.scale.y = setpoint.scale.z = 0.1
            setpoint.color = colour((1.0, 0.9, 0.1))
            out.append(setpoint)
        mode = (parent['mode'] or '?').replace(' ', '_')
        armed = 'ARMED' if parent['armed'] else 'DISARMED'
        out.append(self.text('parent_label', 0, flu((px, py, pz + 0.6)),
                             f'{self.parent}:{mode},{armed}\nU={pz:.2f}m', 0.3, PARENT_COLOUR, f))
        if len(self.parent_trail) >= 2:
            trail = self.marker('parent_trail', 0, Marker.LINE_STRIP, f)
            trail.points = [flu(p) for p in self.parent_trail]
            trail.scale.x = 0.03
            trail.color = colour(PARENT_COLOUR, 0.6)
            out.append(trail)

        cx, cy, cz = m['child']['position']
        state = (m['child']['state'] or '?').upper()
        out.append(self.text('child_label', 0, flu((cx, cy, cz + 1.4)), f'{self.drone}:{state}\nU={cz:.2f}m',
                             0.3, CHILD_COLOUR, f))

        # Distance between the drones, red when closer than min_separation
        if pz > 0.3 or cz > 0.5:
            close = m['separation'] < m['min_separation']
            line = self.marker('separation', 0, Marker.LINE_LIST, f)
            line.points = [flu((px, py, pz)), flu((cx, cy, cz))]
            line.scale.x = 0.02
            line.color = colour((1.0, 0.2, 0.2) if close else (0.8, 0.8, 0.8), 0.7)
            middle = ((px + cx) / 2.0, (py + cy) / 2.0, (pz + cz) / 2.0 + 0.25)
            out += [line, self.text('separation', 1, flu(middle), f'{m["separation"]:.1f}m', 0.3,
                                    (1.0, 0.3, 0.3) if close else (0.85, 0.85, 0.85), f)]

        # Ball: the true one in simulation, and the confirmed detection
        if self.sim_ball is not None:
            ball = self.marker('ball', 0, Marker.SPHERE, f)
            ball.pose.position = point(*self.sim_ball)
            ball.scale.x = ball.scale.y = ball.scale.z = 0.22
            ball.color = colour(BALL_COLOUR)
            out.append(ball)
        if m['ball'] is not None:
            bx, by = m['ball']
            if self.sim_ball is None:
                ball = self.marker('ball', 0, Marker.SPHERE, f)
                ball.pose.position = flu((bx, by, 0.11))
                ball.scale.x = ball.scale.y = ball.scale.z = 0.22
                ball.color = colour(BALL_COLOUR)
                out.append(ball)
            ring = self.marker('ball', 1, Marker.CYLINDER, f)
            ring.pose.position = flu((bx, by, 0.01))
            ring.scale.x = ring.scale.y = 0.8
            ring.scale.z = 0.01
            ring.color = colour(BALL_COLOUR, 0.4)
            out += [ring, self.text('ball', 2, flu((bx + 1.0, by + 2.2, 0.3)), f'BALL_FOUND_BY_{(m["finder"] or "?").upper()}',
                                    0.35, BALL_COLOUR, f)]

        if m['meet'] is not None:
            mx, my = m['meet']
            meet = self.marker('meet', 0, Marker.CYLINDER, f)
            meet.pose.position = flu((mx, my, 0.01))
            meet.scale.x = meet.scale.y = 0.6
            meet.scale.z = 0.01
            meet.color = colour(MEET_COLOUR, 0.5)
            out += [meet, self.text('meet', 1, flu((mx, my, 0.3)), 'MEET', 0.35, MEET_COLOUR, f)]

        # Phase banner over the field
        phase = m['phase']
        if now - self.mission_time > 2.0:
            phase += '_(COORDINATOR_OFFLINE)'
        out.append(self.text('phase', 0, flu((middle_x, middle_y, 5.5)), f'PHASE:{phase}', 0.8, (1.0, 1.0, 1.0), f))
        return out


def main():
    rclpy.init()
    node = VizNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
