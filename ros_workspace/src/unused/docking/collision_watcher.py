#!/usr/bin/env python3
"""
Watches the child and the parent and disarms the child if it is about to hit the parent.

Subscribes
    /<child>/position, /<parent>/position    Vector3  N, E, Up
    /<child>/velocity, /<parent>/velocity    Vector3  N, E, Down (PX4 NED)
    /<child>/state, /<parent>/state          String
    <platform_topic>                         PoseStamped  platform center in the child's frame (optional)

Publishes
    /gcs/<child>/command          String   the action (COMMAND_DISARM by default) when tripped
    /gcs/collision/status         String   idle | no_reference | blind | clear | danger | tripped
    /gcs/collision/alert          String   why it tripped
    /gcs/collision/distance       Float32  child to parent center, horizontal (m)

Run from this folder (with ROS sourced):
    python3 collision_watcher.py --ros-args --params-file collision_watcher.yaml

The landing corridor straight above the platform is always allowed, so docking never trips it.
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Vector3
from std_msgs.msg import Float32, String

try:
    from ros_workspace.src.docking.collision import FrameOffset, Limits, check
except ImportError:  # imported as part of a package
    from .collision import FrameOffset, Limits, check


class CollisionWatcher(Node):

    def __init__(self):
        super().__init__('collision_watcher')

        p = lambda name, default: self.declare_parameter(name, default).value
        self.child = p('child', 'drone_2')
        self.parent = p('parent', 'drone_1')
        self.action = p('action', 'COMMAND_DISARM')
        self.watch_states = list(p('watch_states', ['mission', 'returning_home']))
        self.confirm_ticks = int(p('confirm_ticks', 3))       # in a row before acting
        self.repeat = int(p('repeat', 5))                     # resend the action this many ticks
        self.fresh_age = float(p('fresh_age', 0.5))
        self.docked_max_height = float(p('docked_max_height', 0.10))
        rate = float(p('rate_hz', 20.0))
        self.limits = Limits(
            parent_radius=float(p('parent_radius', 0.40)),
            child_radius=float(p('child_radius', 0.12)),
            margin=float(p('margin', 0.10)),
            parent_height=float(p('parent_height', 0.25)),
            vertical_margin=float(p('vertical_margin', 0.15)),
            corridor_radius=float(p('corridor_radius', 0.12)),
            lookahead=float(p('lookahead', 0.5)),
        )

        self.data = {}      # latest (value, time) per input
        self.offset = FrameOffset()
        self.streak = 0
        self.tripped = False
        self.resend = 0
        self.last_status = None

        for drone in (self.child, self.parent):
            for kind in ('position', 'velocity'):
                self.create_subscription(Vector3, f'/{drone}/{kind}',
                                         self.saver(f'{drone}/{kind}', vector=True),
                                         qos_profile_sensor_data)
            self.create_subscription(String, f'/{drone}/state', self.saver(f'{drone}/state'), 10)
        platform_topic = p('platform_topic', f'/gcs/vision/{self.child}/platform')
        self.create_subscription(PoseStamped, platform_topic,
                                 self.saver('platform', pose=True), 10)

        self.command_pub = self.create_publisher(String, f'/gcs/{self.child}/command', 10)
        self.status_pub = self.create_publisher(String, '/gcs/collision/status', 10)
        self.alert_pub = self.create_publisher(String, '/gcs/collision/alert', 10)
        self.distance_pub = self.create_publisher(Float32, '/gcs/collision/distance', 10)
        self.create_timer(1.0 / rate, self.tick)

        self.get_logger().info(
            f'Watching {self.child} vs {self.parent}: keep-out {self.limits.keepout_radius:.2f} m, '
            f'action {self.action}')

    def saver(self, key, vector=False, pose=False):
        def save(msg):
            if vector:
                value = (msg.x, msg.y, msg.z)
            elif pose:
                value = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)
            else:
                value = msg.data.strip()
            self.data[key] = (value, time.monotonic())
        return save

    def get(self, key, max_age=None):
        if key not in self.data:
            return None
        value, stamp = self.data[key]
        if max_age is not None and time.monotonic() - stamp > max_age:
            return None
        return value

    def tick(self):
        child_state = self.get(f'{self.child}/state')
        parent_state = self.get(f'{self.parent}/state')
        child_pos = self.get(f'{self.child}/position', self.fresh_age)
        parent_pos = self.get(f'{self.parent}/position', self.fresh_age)

        # child back on the ground: ready to watch the next flight
        if child_state == 'disarmed':
            self.tripped = False

        # sitting on the platform before takeoff: learn the offset between the two frames
        on_ground = ('disarmed', 'armed')
        if (child_state in on_ground and parent_state in on_ground and child_pos and parent_pos
                and child_pos[2] <= self.docked_max_height):
            self.offset.from_docked(child_pos, parent_pos)

        if self.resend > 0:
            self.send_action()

        if self.tripped:
            return self.set_status('tripped')
        if child_state not in self.watch_states:
            self.streak = 0
            return self.set_status('idle')
        if child_pos is None:
            self.streak = 0
            return self.set_status('blind')

        rel, clearance = self.relative(child_pos, parent_pos)
        if rel is None:
            self.streak = 0
            return self.set_status('no_reference')

        child_vel = self.get(f'{self.child}/velocity', self.fresh_age) or (0.0, 0.0, 0.0)
        parent_vel = self.get(f'{self.parent}/velocity', self.fresh_age) or (0.0, 0.0, 0.0)
        rel_vel = (parent_vel[0] - child_vel[0], parent_vel[1] - child_vel[1])
        climb = -child_vel[2] + parent_vel[2]   # NED down -> up

        result = check(rel, clearance, rel_vel, climb, self.limits)
        self.distance_pub.publish(Float32(data=float(result.horizontal)))

        if not result.danger:
            self.streak = 0
            return self.set_status('clear')

        # one noisy reading shouldn't drop the drone: wait for a few in a row
        self.streak += 1
        if self.streak < self.confirm_ticks:
            return self.set_status('danger')

        self.tripped = True
        self.resend = self.repeat
        self.send_action()
        self.alert_pub.publish(String(data=result.reason))
        self.get_logger().error(f'{self.child} {result.reason}: sending {self.action}')
        self.set_status('tripped')

    def relative(self, child_pos, parent_pos):
        """Parent center minus child (N, E) and the child's height above the parent's top."""
        platform = self.get('platform', self.fresh_age)
        if platform is not None:
            # camera sees the platform: most direct answer
            rel = (platform[0] - child_pos[0], platform[1] - child_pos[1])
            if parent_pos is not None:
                self.offset.from_vision(child_pos, rel, parent_pos)
            return rel, child_pos[2] - platform[2]

        if parent_pos is None:
            return None, None
        center = self.offset.parent_in_child_frame(parent_pos)
        if center is None:
            return None, None
        rel = (center[0] - child_pos[0], center[1] - child_pos[1])
        if (rel[0] ** 2 + rel[1] ** 2) ** 0.5 <= self.limits.parent_radius:
            # over the parent the rangefinder already measures down to the parent's top
            return rel, child_pos[2]
        # beside it the rangefinder measures down to the ground
        return rel, child_pos[2] - (parent_pos[2] + self.limits.parent_height)

    def send_action(self):
        self.command_pub.publish(String(data=self.action))
        self.resend -= 1

    def set_status(self, status):
        if status != self.last_status:
            self.get_logger().info(f'Status: {status}')
            self.last_status = status
        self.status_pub.publish(String(data=status))


def main():
    rclpy.init()
    node = CollisionWatcher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
