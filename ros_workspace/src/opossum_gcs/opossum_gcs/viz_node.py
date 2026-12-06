#!/usr/bin/env python3
"""RViz view of one drone and of what the GCS knows about it.

Everything is drawn in the "map" frame: the drone's PX4 local frame made
right-handed for RViz as South-East-Up, the same as
reciever/drone_pose_visualizer (x = -North, y = East, z = Up, yaw -> 180 deg - yaw).
North-East-Up itself is left-handed, so RViz would show it mirrored. A
compass at the origin marks N and E.

Subscribes
    /<drone>/position, /<drone>/attitude, /<drone>/state, /<drone>/battery
    /gcs/<drone>/control          PoseStamped  setpoint sent to the drone
    /gcs/vision/<drone>/platform  PoseStamped  raw platform fixes
    /gcs/vision/<drone>/target    PoseStamped  task marker
    /gcs/servo/<drone>/target     PoseStamped  servo hover point (filtered platform + hover_height)
    /gcs/servo/<drone>/status     String
Publishes
    TF map -> <drone>/base_link   body pose, x forward, y left, z up
    /gcs/viz/<drone>/markers      MarkerArray  drone, setpoint, platform, hover point,
                                               task marker, label, compass
    /gcs/viz/<drone>/path         Path         recent flight path
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point, PoseStamped, TransformStamped, Vector3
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


def to_map(n, e, u):
    """North, East, Up -> South, East, Up."""
    return -n, e, u


def map_yaw(ned_yaw):
    """PX4 yaw (0 = North, clockwise) -> yaw about Up in the South-East-Up map."""
    return math.pi - ned_yaw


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
        self.base_frame = f'{self.drone}/base_link'

        self.position = None
        self.position_time = None
        self.attitude = None
        self.state = None
        self.battery = None
        self.servo_status = None
        self.servo_status_time = None
        self.setpoint = Fix()
        self.platform = Fix()
        self.task = Fix()
        self.hover = Fix()
        self.path = Path()
        self.path.header.frame_id = self.frame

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
        self.create_subscription(PoseStamped, f'/gcs/servo/{d}/target',
                                 lambda m: self.hover.update(m, self.now()), 10)
        self.create_subscription(String, f'/gcs/servo/{d}/status', self.on_servo_status, 10)

        self.tf = TransformBroadcaster(self)
        self.marker_pub = self.create_publisher(MarkerArray, f'/gcs/viz/{d}/markers', 10)
        self.path_pub = self.create_publisher(Path, f'/gcs/viz/{d}/path', 10)

        self.create_timer(0.05, self.publish_tf)
        self.create_timer(0.1, self.publish_markers)
        self.create_timer(0.2, self.publish_path)
        self.get_logger().info(f'Drawing {d} in "{self.frame}" (South-East-Up)')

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

    def on_servo_status(self, msg):
        self.servo_status = msg.data
        self.servo_status_time = self.now()

    # --------------------------------------------------------------- outputs

    def publish_tf(self):
        if self.position is None or self.attitude is None:
            return
        roll, pitch, yaw = self.attitude
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
            (float(v) for v in self.position)
        q = quaternion_from_rpy(roll, -pitch, map_yaw(yaw))    # FRD -> FLU
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = q
        self.tf.sendTransform(t)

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

    def delete(self, ns, mid):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.id, m.action = ns, mid, Marker.DELETE
        return m

    def publish_markers(self):
        now = self.now()
        out = MarkerArray()
        out.markers += self.compass_markers()
        out.markers += self.drone_markers(now)
        out.markers += self.setpoint_markers(now)
        out.markers += self.platform_markers(now)
        out.markers += self.hover_markers(now)
        out.markers += self.task_markers(now)
        self.marker_pub.publish(out)

    def compass_markers(self):
        out = []
        for i, (label, dx, dy) in enumerate((('N', -1.0, 0.0), ('E', 0.0, 1.0))):
            arrow = self.marker('compass', i, Marker.ARROW)
            arrow.points = [point(0, 0, 0), point(0.4 * dx, 0.4 * dy, 0)]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.015, 0.035, 0.05
            arrow.color = colour((0.85, 0.85, 0.85), 0.8)
            text = self.marker('compass', 10 + i, Marker.TEXT_VIEW_FACING)
            text.pose.position = point(0.48 * dx, 0.48 * dy, 0.0)
            text.scale.z = 0.08
            text.text = label
            text.color = colour((0.9, 0.9, 0.9))
            out += [arrow, text]
        return out

    def drone_markers(self, now):
        if self.position is None or self.attitude is None:
            return []
        out = []
        size = self.drone_size
        r = size / 2.0
        body = (0.25, 0.25, 0.28)
        for i, angle in enumerate((math.pi / 4, -math.pi / 4)):
            arm = self.marker('drone', i, Marker.CUBE, self.base_frame)
            q = quaternion_from_rpy(0.0, 0.0, angle)
            o = arm.pose.orientation
            o.x, o.y, o.z, o.w = q
            arm.scale.x, arm.scale.y, arm.scale.z = size, 0.015, 0.01
            arm.color = colour(body)
            out.append(arm)
        # Rotors: front pair orange so the heading reads at a glance
        for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
            rotor = self.marker('drone', 2 + i, Marker.CYLINDER, self.base_frame)
            rotor.pose.position = point(sx * r * math.sqrt(0.5), sy * r * math.sqrt(0.5), 0.01)
            rotor.scale.x = rotor.scale.y = 0.45 * size
            rotor.scale.z = 0.004
            rotor.color = colour((1.0, 0.5, 0.1) if sx > 0 else (0.6, 0.6, 0.65), 0.6)
            out.append(rotor)
        nose = self.marker('drone', 6, Marker.ARROW, self.base_frame)
        nose.points = [point(0, 0, 0.012), point(0.6 * size, 0, 0.012)]
        nose.scale.x, nose.scale.y, nose.scale.z = 0.012, 0.03, 0.04
        nose.color = colour((1.0, 0.25, 0.2))
        out.append(nose)

        # Label above the drone. No spaces: RViz text markers misplace and drop
        # space-separated words.
        x, y, z = self.position
        label = self.marker('label', 0, Marker.TEXT_VIEW_FACING)
        label.pose.position = point(x, y, z + 0.2)
        label.scale.z = 0.05
        lines = [f'{self.drone}:{(self.state or "?").upper()}', f'U={z:.2f}m']
        if self.battery is not None and self.battery >= 0:
            lines[-1] += f',batt={self.battery}%'
        if self.servo_status_time is not None and now - self.servo_status_time < 2.0:
            status = self.servo_status
            lines.append('wait' if status.startswith('wait') else status.replace(' ', ''))
        if now - self.position_time > 1.0:
            lines.append(f'NO_TELEMETRY_{now - self.position_time:.0f}s')
        label.text = '\n'.join(lines)
        label.color = colour(STATE_COLOURS.get(self.state, (1.0, 1.0, 1.0)))
        out.append(label)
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

    def hover_markers(self, now):
        if self.hover.age(now) > 1.0:
            return [self.delete('hover', 0), self.delete('hover', 1)]
        cyan = (0.2, 0.85, 1.0)
        x, y, z = self.hover.xyz
        sphere = self.marker('hover', 0, Marker.SPHERE)
        sphere.pose.position = point(x, y, z)
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.1   # ~ 2 x hover_tolerance
        sphere.color = colour(cyan, 0.3)
        drop = self.marker('hover', 1, Marker.LINE_LIST)
        drop.scale.x = 0.004
        drop.color = colour(cyan, 0.6)
        floor = self.platform.xyz[2] if self.platform.xyz is not None else 0.0
        drop.points = [point(x, y, z), point(x, y, floor)]
        return [sphere, drop]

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
