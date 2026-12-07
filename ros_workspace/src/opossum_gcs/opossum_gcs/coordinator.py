"""
Project Opossum: high-level mission coordinator for the parent and child UAVs.

Ball search mission
-------------------
The parent sits on the ground with the child on its landing platform. A pink soccer ball
is somewhere in the 40 x 40 ft area in front of them.

1. The child takes off, flies out sideways to its side of the field and starts searching.
2. The parent takes off, flies out to the other side and starts searching.
3. Each drone sweeps its half in lanes running forward and back, stepping in toward the
   middle. The two innermost lanes stay lane_gap apart, so a search that finds nothing
   ends with the drones still well apart.
4. When either camera confirms the ball, both drones stop. The parent comes down to
   parent_meet_height and flies low to a point just short of the ball. The child then
   flies over at its search height and descends to child_meet_gap above the parent.
5. Docking does not work yet, so the parent lands (PX4 land mode), then the child steps
   aside and lands (firmware ELAND). The docking code is kept below, commented out.

If the ball is not found, the parent lands where it is, then the child. Any failure
(telemetry lost, drones closer than min_separation while searching, a drone leaving its
flight mode, cancellation) also lands the parent first, then the child. The child flies
higher than the parent the whole time, so landing the parent first never brings it down
onto the child.

Interfaces
----------
Child:  ESP32 firmware (child/firmware/main/main.c): /gcs/drone_<id>/command and /control,
        /drone_<id>/state, /position (N, E, Up) and /attitude.
Parent: PX4 through MAVROS on its Jetson: /mavros/state, /mavros/local_position/pose,
        /mavros/setpoint_position/local, /mavros/set_mode and /mavros/cmd/arming.
        MAVROS topics are ENU (x East, y North); they are converted here.
Ball:   geometry_msgs/PoseStamped with the ball's position in the seeing drone's own local
        frame (N, E, Up), on /gcs/vision/<drone>/<ball_topic>.

Frames
------
Routes are planned in a mission frame: origin where the drones start, x forward into the
field (the parent's heading at start), y to the right, z up from each drone's start
height. Each drone's mission frame is mapped into its own PX4 local frame. This assumes
both PX4s share North; set child_field_heading_deg if the child's frame does not.

Do not run manhattan_controller or opossum_mission at the same time: they also send
setpoints to the child.

For RViz, the whole mission (plan, routes, both drones, ball, meeting point) is published
as JSON on /coordinator/mission; viz_node draws it. Try it without hardware with
    ros2 launch opossum_rviz sim.launch.py

Start the mission:
    ros2 action send_goal /coordinator/mission opossum_interfaces/action/Mission "{child_id: 1}" --feedback
"""

import json
import math
import time
from threading import Lock # Lock prevents two threads from reserving the mission at the same time.
import rclpy # The Python library for ROS 2.

from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup # allows ROS callbacks in the same group to overlap.

# MultiThreadedExecutor runs ROS callbacks using multiple worker threads.
from rclpy.executors import MultiThreadedExecutor

from rclpy.node import Node # provides ROS publishers, subscribers, services, and timers.
from rclpy.qos import qos_profile_sensor_data # best effort: matches both best effort and reliable publishers.
from geometry_msgs.msg import PoseStamped, Vector3
from std_msgs.msg import String
from std_srvs.srv import Trigger # ROS service with an empty request and a success/message response.

# MAVROS interfaces for the parent.
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode

# Mission is our custom ROS action defined in Mission.action.
from opossum_interfaces.action import Mission

# Frame math, route planning and command helpers (shared with the simulator).
from opossum_gcs.drone_utils import *

from opossum_gcs.geometry import yaw_to_quaternion


PARENT = 'parent'
CHILD = 'child'

# Steer only from positions newer than this; otherwise keep sending the last setpoint.
CONTROL_TIMEOUT = 0.5

# Ball detections further than this outside the search area are ignored.
BALL_MARGIN = 1.0


class Coordinator(Node):
    def __init__(self):
        # initializes the ROS node with the given name.
        super().__init__('coordinator')

        # Allow telemetry and control callbacks to run while the mission is waiting.
        self.group = ReentrantCallbackGroup()

        # Protect mission reservation and release from overlapping goal requests.
        self.lock = Lock()

        # Track the current mission.
        self.phase = 'IDLE'
        self.active_child = None
        self.reserved = False

        # declare_parameter sets a default and get_parameter reads the configured value.
        # ROS parameters are typed: keep the decimal point on floats when overriding them.

        # Drones
        self.declare_parameter('child_id', 1)                 # DRONE_ID in the child firmware
        self.declare_parameter('parent_name', 'drone_2')      # the parent's name on the vision topics
        self.declare_parameter('parent_mavros', '/mavros')    # '/<namespace>/mavros' if MAVROS runs in a namespace

        # Search field in the mission frame (m): [forward_min, forward_max, right_min, right_max].
        # Default: 40 x 40 ft straight ahead of the drones, centred on them.
        self.declare_parameter('search_area', [0.0, 12.19, -6.1, 6.1])
        # Direction of "forward", clockwise from North in the parent's PX4 frame. NaN: the parent's heading at start.
        self.declare_parameter('field_heading_deg', float('nan'))
        # The same direction in the child's PX4 frame. NaN: same as the parent (both PX4s share North).
        self.declare_parameter('child_field_heading_deg', float('nan'))
        self.declare_parameter('child_side', 'left')          # half the child searches; the parent takes the other
        self.declare_parameter('lane_spacing', 1.5)           # keep at or below the narrower camera's ground footprint
        self.declare_parameter('lane_gap', 3.0)               # distance between the two innermost lanes
        self.declare_parameter('min_separation', 2.0)         # closer than this while searching: land both

        # Heights in m above each drone's start point. Keep the child above the parent.
        self.declare_parameter('child_search_height', 2.0)
        self.declare_parameter('parent_search_height', 1.5)
        self.declare_parameter('parent_meet_height', 0.75)
        self.declare_parameter('child_meet_gap', 0.5)         # child hovers this far above the parent
        self.declare_parameter('meet_standoff', 1.5)          # meet this far short of the ball, toward the start
        self.declare_parameter('meet_hold_time', 5.0)         # hover together this long (docking goes here later)
        self.declare_parameter('child_land_offset', 1.0)      # child steps aside this far before landing; 0 = lands on the parent
        self.declare_parameter('platform_height', 0.2)        # child's start (the parent's platform) above the ground; only for RViz

        # Flight
        self.declare_parameter('rate', 10.0)                  # Hz, setpoint stream to both drones
        self.declare_parameter('lookahead', 1.0)              # max setpoint distance ahead of a drone: about 1 m/s
        self.declare_parameter('waypoint_tolerance', 0.3)
        self.declare_parameter('child_takeoff_time', 7.0)     # firmware arms and climbs on its own for ~6.5 s
        self.declare_parameter('leg_timeout', 60.0)
        self.declare_parameter('search_timeout', 300.0)
        self.declare_parameter('land_timeout', 30.0)

        # Ball detection from vision_node. 'target' (ArUco marker 10) is handy for testing without the ball.
        self.declare_parameter('ball_topic', 'ball')
        self.declare_parameter('confirm_detections', 3)       # detections within confirm_window before it counts
        self.declare_parameter('confirm_window', 2.0)

        p = lambda name: self.get_parameter(name).value

        self.child_id = p('child_id')

        self.search_area = tuple(float(v) for v in p('search_area'))
        if len(self.search_area) != 4:
            raise ValueError('search_area must be [forward_min, forward_max, right_min, right_max]')

        self.field_heading = math.radians(p('field_heading_deg'))
        self.child_field_heading = math.radians(p('child_field_heading_deg'))

        if p('child_side') == 'left':
            self.child_side = -1.0
        elif p('child_side') == 'right':
            self.child_side = 1.0
        else:
            raise ValueError("child_side must be 'left' or 'right'")

        self.lane_spacing = p('lane_spacing')
        self.lane_gap = p('lane_gap')
        self.min_separation = p('min_separation')
        self.child_search_height = p('child_search_height')
        self.parent_search_height = p('parent_search_height')
        self.parent_meet_height = p('parent_meet_height')
        self.child_meet_gap = p('child_meet_gap')
        self.meet_standoff = p('meet_standoff')
        self.meet_hold_time = p('meet_hold_time')
        self.child_land_offset = p('child_land_offset')
        self.platform_height = p('platform_height')
        self.lookahead = p('lookahead')
        self.tolerance = p('waypoint_tolerance')
        self.child_takeoff_time = p('child_takeoff_time')
        self.leg_timeout = p('leg_timeout')
        self.search_timeout = p('search_timeout')
        self.land_timeout = p('land_timeout')
        self.confirm_detections = p('confirm_detections')
        self.confirm_window = p('confirm_window')

        # Parent telemetry from MAVROS, stored as North, East, Up.
        self.parent_local = None
        self.parent_heading = float('nan')   # radians clockwise from North
        self.parent_seen = 0.0
        self.parent_state = None             # latest mavros_msgs/State

        # Child telemetry from its firmware.
        self.child_state = None
        self.child_seen = 0.0
        self.child_local = None
        self.child_position_seen = 0.0
        self.child_yaw = 0.0
        self.child_attitude_seen = 0.0

        self.reset_mission()

        # create_publisher sends messages and create_subscription receives them through callbacks.
        child = f'drone_{self.child_id}'

        # Existing ESP32 firmware topics.
        self.command_pub = self.create_publisher(String, f'/gcs/{child}/command', 10)
        self.control_pub = self.create_publisher(PoseStamped, f'/gcs/{child}/control', 10)
        self.create_subscription(String, f'/{child}/state', self.on_child_state, 10, callback_group=self.group)
        self.create_subscription(Vector3, f'/{child}/position', self.on_child_position, qos_profile_sensor_data, callback_group=self.group)
        self.create_subscription(Vector3, f'/{child}/attitude', self.on_child_attitude, qos_profile_sensor_data, callback_group=self.group)

        # Parent PX4, through MAVROS on its Jetson.
        mavros = p('parent_mavros').rstrip('/')
        self.parent_setpoint_pub = self.create_publisher(PoseStamped, f'{mavros}/setpoint_position/local', 10)
        self.create_subscription(PoseStamped, f'{mavros}/local_position/pose', self.on_parent_pose, qos_profile_sensor_data, callback_group=self.group)
        self.create_subscription(State, f'{mavros}/state', self.on_parent_state, qos_profile_sensor_data, callback_group=self.group)
        self.set_mode_client = self.create_client(SetMode, f'{mavros}/set_mode', callback_group=self.group)
        self.arming_client = self.create_client(CommandBool, f'{mavros}/cmd/arming', callback_group=self.group)

        # Ball detections from either camera.
        ball = p('ball_topic')
        self.create_subscription(PoseStamped, f'/gcs/vision/{child}/{ball}', self.on_child_ball, 10, callback_group=self.group)
        self.create_subscription(PoseStamped, f'/gcs/vision/{p("parent_name")}/{ball}', self.on_parent_ball, 10, callback_group=self.group)

        # DOCKING (disabled until docking works; see dock_child below).
        # TODO (Gauri): Confirm docking command and state topics and types.
        # self.docking_state = None
        # self.docking_pub = self.create_publisher(String, f'/TODO/docking/{child}/command', 10)
        # self.create_subscription(String, f'/TODO/docking/{child}/state', self.on_child_docking, 10, callback_group=self.group)

        # Publish the overall coordinator state, and the whole mission for RViz (viz_node).
        self.phase_pub = self.create_publisher(String, '/coordinator/state', 10)
        self.mission_pub = self.create_publisher(String, '/coordinator/mission', 10)

        self.action_server = ActionServer(self, Mission, '/coordinator/mission', execute_callback=self.execute_mission, goal_callback=self.accept_goal, cancel_callback=self.cancel_goal, callback_group=self.group)
        self.create_service(Trigger, '/coordinator/status', self.status_callback, callback_group=self.group)
        self.create_timer(1.0 / p('rate'), self.control_loop, callback_group=self.group)
        self.create_timer(0.5, self.publish_phase, callback_group=self.group)
        self.create_timer(0.1, self.publish_mission, callback_group=self.group)

        self.get_logger().info('Project Opossum coordinator initialized')

    # Clear everything a previous mission left behind.
    def reset_mission(self):
        self.frame = {PARENT: None, CHILD: None}     # MissionFrame per drone
        self.plan = {PARENT: None, CHILD: None}      # (outbound, sweep) waypoints per drone
        self.route = {PARENT: None, CHILD: None}     # waypoints a drone is flying now; None = not steering it
        self.setpoint = {PARENT: None, CHILD: None}  # last setpoint sent, mission frame
        self.yaw = {PARENT: 0.0, CHILD: 0.0}         # heading held in flight, radians in each local frame
        self.searching = {PARENT: False, CHILD: False}
        self.hits = {PARENT: [], CHILD: []}          # recent detection times per drone
        self.ball = None                              # (forward, right) in the mission frame once confirmed
        self.finder = None
        self.meet_point = None                        # (forward, right) where the drones meet
        self.parent_offboard = False                  # stream offboard setpoints to the parent
        self.parent_flying = False
        self.child_flying = False
        self.check_separation = False

    # Receive parent telemetry. MAVROS is ENU: x East, y North, yaw counter-clockwise from East.
    def on_parent_pose(self, msg):
        position = msg.pose.position

        self.parent_local = enu_to_local(position.x, position.y, position.z)
        self.parent_heading = heading_from_enu(msg.pose.orientation)
        self.parent_seen = time.monotonic() # monotonic returns a clock value for measuring elapsed time.

    def on_parent_state(self, msg):
        self.parent_state = msg

    # Receive child telemetry.
    def on_child_state(self, msg):
        self.child_state = msg.data.strip().lower() # remove surrounding whitespace and convert to lowercase.
        self.child_seen = time.monotonic()

    def on_child_position(self, msg):
        self.child_local = (msg.x, msg.y, msg.z)
        self.child_position_seen = time.monotonic()

    def on_child_attitude(self, msg):
        self.child_yaw = msg.z
        self.child_attitude_seen = time.monotonic()

    # Receive ball detections.
    def on_child_ball(self, msg):
        self.on_ball(CHILD, msg)

    def on_parent_ball(self, msg):
        self.on_ball(PARENT, msg)

    # The ball counts once one camera has seen it confirm_detections times within confirm_window.
    def on_ball(self, drone, msg):
        if not self.searching[drone] or self.ball is not None:
            return

        point = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

        if not all(math.isfinite(v) for v in point):
            return

        x, y, _ = self.frame[drone].to_mission(point)
        x_min, x_max, y_min, y_max = self.search_area

        # Something pink outside the field is not our ball.
        if not (x_min - BALL_MARGIN <= x <= x_max + BALL_MARGIN and y_min - BALL_MARGIN <= y <= y_max + BALL_MARGIN):
            return

        now = time.monotonic()
        self.hits[drone] = [t for t in self.hits[drone] if now - t <= self.confirm_window] + [now]

        if len(self.hits[drone]) < self.confirm_detections:
            return

        self.ball = (x, y)
        self.finder = drone

        # Stop searching where they are; the mission thread takes it from here.
        for other in (PARENT, CHILD):
            if self.searching[other]:
                self.searching[other] = False
                self.hold(other)

        self.get_logger().info(f'{drone} found the ball: {x:.1f} m forward, {y:.1f} m right')

    # Send a command to the child firmware.
    def send(self, publisher, command):
        msg = String()
        msg.data = command

        # publish sends the message to the ROS topic.
        publisher.publish(msg)

        # get_logger provides ROS logging functions.
        self.get_logger().info(f'Sent command: {command}')

    

    # Update the current mission phase.
    def set_phase(self, phase):
        self.phase = phase
        self.publish_phase()

        self.get_logger().info(f'Mission phase: {phase}')

    def publish_phase(self):
        msg = String()
        msg.data = self.phase

        self.phase_pub.publish(msg)

    # Publish the whole mission for RViz as JSON. Everything is in the mission frame: x forward,
    # y right, z up from the ground (the parent's start). Child heights are measured from its
    # start on the platform, so platform_height is added to them.
    def publish_mission(self):
        if self.parent_local is None or self.child_local is None:
            return

        # Before a mission, preview the plan from where the drones are now.
        frames = self.frame if self.frame[PARENT] is not None else self.make_frames()
        plan = self.plan if self.plan[PARENT] is not None else self.plan_routes()

        lift = {PARENT: 0.0, CHILD: self.platform_height}
        heights = {PARENT: self.parent_search_height, CHILD: self.child_search_height}

        def points(drone, waypoints):
            return [[round(x, 3), round(y, 3), round(z + lift[drone], 3)] for x, y, z in waypoints]

        drones = {}

        for drone in (PARENT, CHILD):
            local, _ = self.local_position(drone)
            route = self.route[drone]
            setpoint = self.setpoint[drone]
            outbound, sweep = plan[drone]
            takeoff = [(0.0, 0.0, 0.0), (0.0, 0.0, heights[drone])]

            drones[drone] = {
                'position': points(drone, [frames[drone].to_mission(local)])[0],
                'plan': points(drone, takeoff + outbound + sweep),
                'route': points(drone, list(route)) if route else [],
                'setpoint': points(drone, [setpoint])[0] if route and setpoint is not None else None,
                'searching': self.searching[drone],
            }

        drones[PARENT]['yaw'] = round(self.parent_heading - frames[PARENT].heading, 4)   # clockwise from forward
        drones[PARENT]['mode'] = self.parent_mode()
        drones[PARENT]['armed'] = self.parent_armed()
        drones[CHILD]['state'] = self.child_state

        parent_xy = drones[PARENT]['position'][:2]
        child_xy = drones[CHILD]['position'][:2]
        child = frames[CHILD]

        mission = {
            'phase': self.phase,
            # Mission origin (on the ground) and forward direction in the child's local frame
            # (N, E, Up; heading clockwise from North), for the RViz transform.
            'origin': [child.north, child.east, child.up - self.platform_height],
            'heading': child.heading,
            'field': list(self.search_area),
            'lane_gap': self.lane_gap,
            'min_separation': self.min_separation,
            'separation': round(math.dist(parent_xy, child_xy), 3),
            'parent': drones[PARENT],
            'child': drones[CHILD],
            'ball': None if self.ball is None else [round(v, 3) for v in self.ball],
            'finder': self.finder,
            'meet': None if self.meet_point is None else [round(v, 3) for v in self.meet_point],
        }

        msg = String()
        msg.data = json.dumps(mission)

        self.mission_pub.publish(msg)

    # Check whether telemetry was recently received.
    def fresh(self, timestamp, max_age=3.0):
        return timestamp != 0.0 and time.monotonic() - timestamp < max_age

    def parent_armed(self):
        return self.parent_state is not None and self.parent_state.armed

    def parent_mode(self):
        return None if self.parent_state is None else self.parent_state.mode

    def parent_in_offboard(self):
        return self.parent_armed() and self.parent_mode() == 'OFFBOARD'

    # Latest local position of a drone and when it arrived.
    def local_position(self, drone):
        if drone == PARENT:
            return self.parent_local, self.parent_seen

        return self.child_local, self.child_position_seen

    # Current position of a drone in the mission frame, or None.
    def position(self, drone):
        local, _ = self.local_position(drone)

        if local is None or self.frame[drone] is None:
            return None

        return self.frame[drone].to_mission(local)

    # Horizontal distance between the drones, or None.
    def separation(self):
        parent = self.position(PARENT)
        child = self.position(CHILD)

        if parent is None or child is None:
            return None

        return math.hypot(parent[0] - child[0], parent[1] - child[1])

    # Fly a drone through waypoints (mission frame). It holds at the last one.
    def fly(self, drone, waypoints):
        self.route[drone] = [tuple(float(v) for v in waypoint) for waypoint in waypoints]

    # Stop a drone where it is.
    def hold(self, drone):
        here = self.position(drone)

        if here is not None:
            self.fly(drone, [here])

    # True once a drone has reached the last waypoint of its route.
    def route_done(self, drone):
        route = self.route[drone]
        here = self.position(drone)

        if not route or here is None:
            return False

        return len(route) == 1 and distance(here, route[0]) <= self.tolerance

    # Runs at `rate`: steer both drones along their routes.
    def control_loop(self):
        for drone in (PARENT, CHILD):
            self.update_setpoint(drone)

        # PX4 leaves offboard mode if this stream stops, so it runs whenever the parent is ours.
        if self.parent_offboard:
            self.publish_parent_setpoint()

        # The firmware forwards setpoints straight to PX4 while 'armed' on the ground, so only send them in flight.
        if self.route[CHILD] is not None and self.child_state == 'mission':
            self.publish_child_setpoint()

    def update_setpoint(self, drone):
        route = self.route[drone]
        local, seen = self.local_position(drone)

        if not route or local is None or self.frame[drone] is None:
            return

        # Stale position: keep sending the last setpoint rather than steering from an old fix.
        if time.monotonic() - seen > CONTROL_TIMEOUT:
            return

        here = self.frame[drone].to_mission(local)

        # Move on from waypoints already reached; the last one stays as the hold point.
        while len(route) > 1 and distance(here, route[0]) <= self.tolerance:
            route.pop(0)

        self.setpoint[drone] = step_toward(here, route[0], self.lookahead)

    def publish_parent_setpoint(self):
        if self.setpoint[PARENT] is None:
            return

        local = self.frame[PARENT].to_local(self.setpoint[PARENT])

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        # MAVROS is ENU
        p = msg.pose.position
        p.x, p.y, p.z = (float(v) for v in local_to_enu(*local))
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = enu_orientation(self.yaw[PARENT])

        self.parent_setpoint_pub.publish(msg)

    def publish_child_setpoint(self):
        if self.setpoint[CHILD] is None:
            return

        north, east, up = self.frame[CHILD].to_local(self.setpoint[CHILD])

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'px4_local_ned'   # firmware convention: x North, y East, z Up
        msg.pose.position.x = float(north)
        msg.pose.position.y = float(east)
        msg.pose.position.z = float(up)

        # Yaw-only quaternion; the firmware takes yaw back out with atan2.
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = yaw_to_quaternion(self.yaw[CHILD])

        self.control_pub.publish(msg)

    # Why the drones are not ready for a mission, or None.
    def readiness_problem(self):
        if self.parent_state is None or not self.parent_state.connected:
            return 'MAVROS is not connected to the parent PX4'

        # MAVROS only publishes local_position/pose while PX4 has a local position estimate.
        if not self.fresh(self.parent_seen):
            return 'no parent local position'

        if self.parent_armed():
            return 'parent is already armed'

        if not self.fresh(self.child_position_seen) or not self.fresh(self.child_attitude_seen) or not self.fresh(self.child_seen, 5.0):
            return 'no child telemetry'

        if self.child_state != 'disarmed':
            return f'child is {self.child_state}, not disarmed'

        return None

    # Respond to coordinator status requests.
    def status_callback(self, request, response):
        ready = 'busy' if self.reserved else (self.readiness_problem() or 'yes')

        response.success = True
        response.message = f'phase={self.phase}, ball={self.ball}, child={self.child_state}, parent_armed={self.parent_armed()}, ready={ready}'

        return response

    # Accept one mission at a time when the system is ready.
    def accept_goal(self, goal_request):
        # with acquires the lock and automatically releases it when leaving the block.
        with self.lock:
            if self.reserved:
                reason = 'a mission is already running'
            elif goal_request.child_id != self.child_id:
                reason = f'child {goal_request.child_id} is not assigned (child_id is {self.child_id})'
            else:
                reason = self.readiness_problem()

            if reason is not None:
                self.get_logger().warn(f'Mission rejected: {reason}')
                return GoalResponse.REJECT

            self.reserved = True

            return GoalResponse.ACCEPT

    # Accept mission cancellation requests.
    def cancel_goal(self, goal_handle):
        return CancelResponse.ACCEPT

    # Check conditions that prevent mission progression.
    def check_safety(self, goal_handle):
        if not rclpy.ok():
            return 'ROS shutdown'

        if goal_handle.is_cancel_requested:
            return 'mission cancelled'

        # Check whether telemetry is still being received.
        if not self.fresh(self.parent_seen):
            return 'parent telemetry lost'

        # The firmware re-publishes its state every 2 s.
        if not self.fresh(self.child_position_seen) or not self.fresh(self.child_seen, 5.0):
            return 'child telemetry lost'

        if self.child_state == 'killed':
            return 'child flight terminated'

        if self.child_flying and self.child_state != 'mission':
            return f'child left its mission (state: {self.child_state})'

        if self.parent_flying:
            if not self.parent_state.connected:
                return 'MAVROS lost its connection to the parent PX4'

            if not self.parent_armed():
                return 'parent disarmed in flight'

            if self.parent_mode() != 'OFFBOARD':
                return f'parent left offboard mode for {self.parent_mode()} (pilot or PX4 failsafe took over)'

        if self.check_separation:
            gap = self.separation()

            if gap is not None and gap < self.min_separation:
                return f'drones only {gap:.1f} m apart'

        return None

    # Wait until done() returns True. With a goal_handle, safety is checked throughout;
    # without one (while aborting) it only waits.
    def wait_until(self, goal_handle, done, timeout, stage):
        start = time.monotonic()

        while rclpy.ok():

            if goal_handle is not None:
                error = self.check_safety(goal_handle)

                if error is not None:
                    return error

            if done():
                return None

            if timeout is not None and time.monotonic() - start >= timeout:
                return f'{stage} timed out'

            if goal_handle is not None:
                feedback = Mission.Feedback()
                feedback.phase = self.phase
                feedback.detail = f'Waiting for {stage}'

                # publish_feedback sends progress updates to the action client.
                goal_handle.publish_feedback(feedback)

            # sleep pauses this mission thread while other ROS callbacks can run.
            time.sleep(0.2)

        return 'ROS shutdown'

    def pause(self, goal_handle, seconds, stage):
        end = time.monotonic() + seconds

        return self.wait_until(goal_handle, lambda: time.monotonic() >= end, None, stage)

    # Mission frames with their origins at the drones' current positions.
    def make_frames(self):
        heading = self.parent_heading if math.isnan(self.field_heading) else self.field_heading
        child_heading = heading if math.isnan(self.child_field_heading) else self.child_field_heading

        return {PARENT: MissionFrame(self.parent_local, heading), CHILD: MissionFrame(self.child_local, child_heading)}

    # Search routes (outbound, sweep): the child takes child_side, the parent the other half.
    def plan_routes(self):
        return {
            CHILD: search_route(self.search_area, self.child_side, self.child_search_height, self.lane_spacing, self.lane_gap),
            PARENT: search_route(self.search_area, -self.child_side, self.parent_search_height, self.lane_spacing, self.lane_gap),
        }

    # Fix both mission frames at the drones' start positions and plan the search.
    def plan_mission(self):
        self.frame = self.make_frames()

        # Each drone keeps the heading it starts with.
        self.yaw[PARENT] = self.parent_heading
        self.yaw[CHILD] = self.child_yaw

        self.plan = self.plan_routes()

        for drone in (CHILD, PARENT):
            lanes = [round(waypoint[1], 2) for waypoint in self.plan[drone][1][::2]]
            self.get_logger().info(f'{drone} lanes (m right of start): {lanes}')

    # Arm the child firmware and let it take off from the parent's platform.
    def child_takeoff(self, goal_handle):
        # COMMAND_ARM prepares the firmware, not physical PX4 arming.
        arm = retry(lambda: self.send(self.command_pub, 'COMMAND_ARM'), lambda: self.child_state == 'armed')
        error = self.wait_until(goal_handle, arm, 20.0, 'child firmware preparation')

        if error is not None:
            return error

        # MISSION_START arms PX4 and climbs; the firmware follows our setpoints after that.
        start = retry(lambda: self.send(self.command_pub, 'COMMAND_MISSION_START'), lambda: self.child_state == 'mission')
        error = self.wait_until(goal_handle, start, 20.0, 'child mission start')

        if error is not None:
            return error

        self.child_flying = True
        started = time.monotonic()
        self.fly(CHILD, [(0.0, 0.0, self.child_search_height)])

        airborne = lambda: time.monotonic() - started >= self.child_takeoff_time and self.route_done(CHILD)

        return self.wait_until(goal_handle, airborne, self.leg_timeout, 'child takeoff')

    # Child flies sideways to its outer lane, then starts its sweep.
    def child_outbound(self, goal_handle):
        outbound, sweep = self.plan[CHILD]
        self.fly(CHILD, outbound)

        error = self.wait_until(goal_handle, lambda: self.route_done(CHILD), self.leg_timeout, 'child outbound')

        if error is None:
            self.fly(CHILD, sweep)
            self.searching[CHILD] = True

        return error

    # Arm the parent in offboard mode and climb to its search height.
    def parent_takeoff(self, goal_handle):
        gap = self.separation()

        if gap is None or gap < self.min_separation:
            return 'child is too close for the parent to take off'

        # From here until the ball is found, the drones must stay apart.
        self.check_separation = True

        self.fly(PARENT, [(0.0, 0.0, self.parent_search_height)])
        self.parent_offboard = True

        # PX4 only accepts offboard mode once setpoints have been streaming for a moment.
        error = self.pause(goal_handle, 1.5, 'parent setpoint stream')

        if error is not None:
            return error

        def arm():
            if self.parent_mode() != 'OFFBOARD':
                parent_set_mode(self, 'OFFBOARD')

            if not self.parent_armed():
                parent_arm(self)

        error = self.wait_until(goal_handle, retry(arm, self.parent_in_offboard), 15.0, 'parent arming')

        if error is not None:
            return error

        self.parent_flying = True

        return self.wait_until(goal_handle, lambda: self.route_done(PARENT), self.leg_timeout, 'parent takeoff')

    # Parent flies sideways to its outer lane, then starts its sweep (unless the child already found the ball).
    def parent_outbound(self, goal_handle):
        outbound, sweep = self.plan[PARENT]
        self.fly(PARENT, outbound)

        arrived = lambda: self.route_done(PARENT) or self.ball is not None
        error = self.wait_until(goal_handle, arrived, self.leg_timeout, 'parent outbound')

        if error is None and self.ball is None:
            self.fly(PARENT, sweep)
            self.searching[PARENT] = True

        return error

    # Wait until the ball is found, both sweeps are done, or search_timeout runs out.
    def search(self, goal_handle):
        started = time.monotonic()

        def finished():
            if self.ball is not None:
                return True

            if self.route_done(PARENT) and self.route_done(CHILD):
                return True

            return time.monotonic() - started >= self.search_timeout

        error = self.wait_until(goal_handle, finished, None, 'search')

        self.searching[PARENT] = False
        self.searching[CHILD] = False

        if error is None and self.ball is None:
            self.get_logger().warn('Ball not found: landing the parent, then the child')

        return error

    # Bring the drones together next to the ball: parent low, child just above it.
    def meet(self, goal_handle):
        # The drones now come together on purpose; height keeps them apart instead of distance.
        self.check_separation = False

        ball_x, ball_y = self.ball
        meet_x = ball_x - self.meet_standoff
        meet_y = ball_y
        self.meet_point = (meet_x, meet_y)
        child_height = self.parent_meet_height + self.child_meet_gap

        # Child waits at its search height, above anything the parent does.
        self.hold(CHILD)

        # Parent comes down where it is, then flies low to the meeting point.
        parent_x, parent_y, _ = self.position(PARENT)
        self.fly(PARENT, [(parent_x, parent_y, self.parent_meet_height), (meet_x, meet_y, self.parent_meet_height)])

        error = self.wait_until(goal_handle, lambda: self.route_done(PARENT), self.leg_timeout, 'parent to meeting point')

        if error is not None:
            return error

        # Child flies over at its search height, then comes down to just above the parent.
        transit = max(self.child_search_height, child_height)
        self.fly(CHILD, [(meet_x, meet_y, transit), (meet_x, meet_y, child_height)])

        error = self.wait_until(goal_handle, lambda: self.route_done(CHILD), self.leg_timeout, 'child to meeting point')

        if error is not None:
            return error

        self.set_phase('MEET_HOLD')

        return self.pause(goal_handle, self.meet_hold_time, 'meet hold')

    # PX4 land mode where the parent is, then stop the offboard stream.
    def land_parent(self, goal_handle):
        self.parent_flying = False

        landing = lambda: not self.parent_armed() or self.parent_mode() == 'AUTO.LAND'
        land = retry(lambda: parent_set_mode(self, 'AUTO.LAND'), landing, 0.5)
        error = self.wait_until(goal_handle, land, 5.0, 'parent land command')

        self.parent_offboard = False
        self.route[PARENT] = None

        return error

    # Firmware ELAND: PX4 land mode where the child is.
    def land_child(self, goal_handle):
        self.child_flying = False

        landing = lambda: self.child_state in ('landing', 'disarmed')
        land = retry(lambda: self.send(self.command_pub, 'COMMAND_ELAND'), landing)
        error = self.wait_until(goal_handle, land, 5.0, 'child land command')

        self.route[CHILD] = None

        return error

    # Land the parent, then the child.
    def land_both(self, goal_handle):
        self.check_separation = False

        # A timed-out search can end mid-lane: stop both first.
        if self.ball is None:
            self.hold(PARENT)
            self.hold(CHILD)

        self.set_phase('LANDING_PARENT')
        error = self.land_parent(goal_handle)

        if error is not None:
            return error

        deadline = time.monotonic() + self.land_timeout
        error = self.wait_until(goal_handle, lambda: not self.parent_armed() or time.monotonic() >= deadline, None, 'parent landing')

        if error is not None:
            return error

        if self.parent_armed():
            self.get_logger().warn('Parent still armed after land_timeout: landing the child anyway')

        # After meeting, the child is right above the parent: step aside so it lands on the ground.
        if self.ball is not None and self.child_land_offset > 0.0:
            self.set_phase('CHILD_SIDESTEP')

            x, y, z = self.position(CHILD)
            self.fly(CHILD, [(x, y + self.child_side * self.child_land_offset, z)])

            error = self.wait_until(goal_handle, lambda: self.route_done(CHILD), self.leg_timeout, 'child sidestep')

            if error is not None:
                return error

        self.set_phase('LANDING_CHILD')
        error = self.land_child(goal_handle)

        if error is not None:
            return error

        deadline = time.monotonic() + self.land_timeout

        return self.wait_until(goal_handle, lambda: self.child_state == 'disarmed' or time.monotonic() >= deadline, None, 'child landing')

    # ------------------------------------------------------------------------------------
    # DOCKING (disabled until docking works)
    #
    # The meeting already puts the parent low with the child just above it, which is where
    # docking starts. To re-enable: uncomment this block, the docking topics in __init__,
    # the DOCKING stages in execute_mission and the cancel in stop_mission, then land only
    # the parent (carrying the child) instead of calling land_both().
    # The old prepare_recovery() (TODO_PREPARE_RECOVERY on the parent's String topic) is
    # replaced by meet(): the parent is now flown directly through PX4.
    # ------------------------------------------------------------------------------------
    #
    # # Receive child docking states.
    # def on_child_docking(self, msg):
    #     self.docking_state = msg.data.strip().lower()
    #
    # # Begin the alignment and docking sequence.
    # def dock_child(self, goal_handle):
    #     self.docking_state = None
    #
    #     # Docking flies the child and ends with it disarmed: stop steering it here.
    #     self.route[CHILD] = None
    #     self.child_flying = False
    #
    #     # TODO (Gauri): Confirm docking command and result states.
    #     # Manhattan arrival alone does not confirm physical docking.
    #     self.send(self.docking_pub, 'TODO_START')
    #
    #     def docked():
    #         if self.docking_state == 'todo_failed':
    #             raise RuntimeError('docking failed')
    #
    #         return self.docking_state == 'todo_docked_and_disarmed'
    #
    #     return self.wait_until(goal_handle, docked, 120.0, 'docking')
    #
    # # Confirm docking and child disarming.
    # def verify_landing(self, goal_handle):
    #     # TODO (Gauri & firmware team): Verify physical docking and PX4 disarm.
    #     if self.docking_state != 'todo_docked_and_disarmed':
    #         return 'physical docking and disarm not confirmed'
    #
    #     return self.wait_until(goal_handle, lambda: self.child_state == 'disarmed', 20.0, 'landing confirmation')

    # Execute the complete parent-child mission.
    def execute_mission(self, goal_handle):
        child_id = goal_handle.request.child_id

        self.active_child = child_id
        self.reset_mission()

        # Result stores the final response returned to the action client.
        result = Mission.Result()
        error = None

        try:
            self.plan_mission()

            # The child takes off from the parent's platform and flies out to its side.
            self.set_phase('CHILD_TAKEOFF')
            error = self.child_takeoff(goal_handle)

            if error is None:
                self.set_phase('CHILD_OUTBOUND')
                error = self.child_outbound(goal_handle)

            # The parent takes off once the child is clear, then flies out to the other side.
            if error is None:
                self.set_phase('PARENT_TAKEOFF')
                error = self.parent_takeoff(goal_handle)

            if error is None:
                self.set_phase('PARENT_OUTBOUND')
                error = self.parent_outbound(goal_handle)

            # Both sweep their halves until the ball is found or the lanes run out.
            if error is None:
                self.set_phase('SEARCHING')
                error = self.search(goal_handle)

            # Found: parent low, child just above it.
            if error is None and self.ball is not None:
                self.set_phase('MEETING')
                error = self.meet(goal_handle)

            # DOCKING (disabled until docking works).
            # if error is None and self.ball is not None:
            #     self.set_phase('DOCKING')
            #     error = self.dock_child(goal_handle)
            #
            # if error is None and self.ball is not None:
            #     self.set_phase('VERIFY_LANDING')
            #     error = self.verify_landing(goal_handle)

            # Land the parent, then the child.
            if error is None:
                error = self.land_both(goal_handle)

        except Exception as exception:
            error = f'unexpected error: {exception!r}'

        try:
            if error is None and self.ball is not None:
                self.set_phase('COMPLETE')
                result.success = True
                result.message = f'The {self.finder} found the ball at {self.ball[0]:.1f} m forward, {self.ball[1]:.1f} m right; both drones landed'
                # succeed marks the ROS action as successfully completed.
                goal_handle.succeed()

            elif error is None:
                self.set_phase('NOT_FOUND')
                result.success = False
                result.message = 'Ball not found; both drones landed'
                # abort marks the action as failed.
                goal_handle.abort()

            else:
                try:
                    self.stop_mission(error)
                except Exception as exception:
                    self.get_logger().error(f'Abort failed: {exception!r}')

                result.success = False
                result.message = error + '; operator must verify aircraft safety'

                if goal_handle.is_cancel_requested:
                    # canceled marks the action as cancelled.
                    goal_handle.canceled()
                else:
                    goal_handle.abort()

                self.get_logger().error(result.message)

            return result

        finally:
            # Stop steering both drones and release the coordinator.
            self.route = {PARENT: None, CHILD: None}
            self.parent_offboard = False
            self.searching = {PARENT: False, CHILD: False}

            with self.lock:
                self.active_child = None
                self.reserved = False

    # Abort: land the parent, then the child. A parent that has left offboard mode is left to
    # its pilot or PX4 failsafe.
    def stop_mission(self, error):
        # DOCKING (disabled): cancel docking first if it was running.
        # if self.phase == 'DOCKING' or self.phase == 'VERIFY_LANDING':
        #     # TODO (Gauri): Confirm docking cancellation command.
        #     self.send(self.docking_pub, 'TODO_CANCEL')

        self.set_phase('ABORTING')
        self.get_logger().error(f'Aborting: {error}')

        if not rclpy.ok():
            return

        self.check_separation = False
        self.searching = {PARENT: False, CHILD: False}

        # The child hovers while the parent lands, unless the child is the one in trouble.
        child_ok = self.child_state == 'mission' and self.fresh(self.child_position_seen)

        if child_ok:
            self.hold(CHILD)
        else:
            self.stop_child()

        if self.parent_in_offboard():
            self.land_parent(None)

        elif self.parent_armed():
            self.get_logger().error('Parent is armed but not in offboard mode: leaving it to the pilot / PX4 failsafe')

        self.parent_offboard = False

        # Then the child, once the parent is down.
        if child_ok:
            deadline = time.monotonic() + self.land_timeout
            self.wait_until(None, lambda: not self.parent_armed() or time.monotonic() >= deadline, None, 'parent landing')
            self.stop_child()

        self.set_phase('STOPPED')

    # Land the child if it is flying, or disarm it if it is still on the platform.
    def stop_child(self):
        if self.child_state == 'armed':
            disarm = retry(lambda: self.send(self.command_pub, 'COMMAND_DISARM'), lambda: self.child_state == 'disarmed')
            self.wait_until(None, disarm, 5.0, 'child disarm')

        elif self.child_state in ('mission', 'returning_home'):
            self.land_child(None)


# Initialize ROS 2 and run the coordinator.
def main():
    rclpy.init()
    node = Coordinator()
    # Use four ROS worker threads so waiting does not block incoming telemetry.
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        # spin processes ROS callbacks until shutdown.
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        # shutdown stops the executor and waits for its workers to finish.
        executor.shutdown()

        node.action_server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
