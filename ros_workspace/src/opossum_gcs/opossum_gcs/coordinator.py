"""
Project Opossum: high-level mission coordinator for the parent and child UAVs.

Dual-drone grid search (air launch, landing on the parent)
---------------------------------------------------------
The parent sits on the ground with the child on its landing platform, at the edge of the
40 x 40 ft field in front of them.

1. PARENT_TAKEOFF   The parent takes off carrying the child and hovers over its start at
                    parent_launch_height.
2. CHILD_LAUNCH     The child arms on the platform and climbs straight up off it,
                    child_launch_clearance above where it armed. The parent holds its hover.
3. CHILD_OUTBOUND   The child flies out sideways to the outer lane of its half (child_side).
4. PARENT_OUTBOUND  Once the child is min_separation away, the parent flies out to the outer
                    lane of the other half.
5. MAPPING          Each drone sweeps its half in lanes running forward and back, stepping in
                    toward the middle. The two innermost lanes stay lane_gap apart.
                    mission_mode map: a ball either camera confirms is only marked; both finish
                    their sweeps. mission_mode search: the first confirmed ball ends both sweeps.
6. RETURNING        The child moves to its wait point, child_wait_offset to its side of the
                    start; then the parent flies back over the start.
7. PARENT_LANDING   PX4 AUTO.LAND over the start.
8. PARENT_ESTOP     The parent must be down and disarmed before the child comes near it. PX4
                    disarms by itself a moment after touchdown; if it is still armed
                    parent_disarm_wait s after touchdown, it is force-disarmed (the KILL of the
                    RViz panel: MAV_CMD_COMPONENT_ARM_DISARM, 21196), but only once it is down.
                    The child waits until the parent has stayed disarmed for estop_settle s.
9. CHILD_APPROACH   The child flies over where the parent landed at its search height, then
                    comes down to dock_approach_height above the platform.
10. CHILD_FIND_PLATFORM  It waits dock_find_time for child_vision to see the platform tags,
                    then flies a slow square spiral around that point (dock_search_step rings out
                    to dock_search_radius) until it does: the child's own position drifts.
11. CHILD_DOCKING   The tag-guided landing of opossum_teleop/docking.py (the one child_teleop's Y
                    flies): it slides over the platform centre and only comes down while centred
                    on it; a few cm above its resting height the motors are cut (COMMAND_KILL),
                    then COMMAND_DISARM puts the firmware back to disarmed.
    No platform found, the docking timing out, or the parent arming again: the child climbs
    back up and lands at its wait point instead (CHILD_LANDING_ASIDE).

Any failure (telemetry lost, drones closer than min_separation while sweeping, a drone leaving
its flight mode, cancellation) aborts: a child flying near the parent first moves out to its
wait point, then the parent lands, then the child.

Interfaces
----------
Child:  ESP32 firmware (child/firmware/main/main.c): /gcs/drone_<id>/command and /control,
        /drone_<id>/state, /position (N, E, Up) and /attitude. Its Up is its downward distance
        sensor: height above whatever is under it. On the parent's platform it reads ~0 (also in
        the air, so the firmware's 1.5 m takeoff climbs 1.5 m above the platform); once it
        slides off the parent it jumps to the height above the ground. The child's heights here
        are all of that kind: search and wait heights above the ground, docking heights above
        the platform. Platform fixes from child_vision: /gcs/vision/drone_<id>/platform (local N, E, Up).
Parent: PX4 through MAVROS on its Jetson (parent_mavros: /mavros; '' if MAVROS is at the root):
        state, extended_state, local_position/pose, setpoint_position/local, set_mode,
        cmd/arming, cmd/command. MAVROS topics are ENU (x East, y North); converted here.
Ball:   geometry_msgs/PoseStamped with the ball's position in the seeing drone's own local
        frame (N, E, Up), on /gcs/vision/<drone>/<ball_topic>. Optional: without vision
        running the mission just maps.

Frames
------
Routes are planned in a mission frame: origin where the drones start, x forward into the
field (the parent's heading at start), y to the right, z up from each drone's start height
(the child's z is its distance-sensor height). Each drone's mission frame is mapped into its
own PX4 local frame. This assumes both PX4s share North; set child_field_heading_deg if the
child's frame does not. Both frames start at the same point (the child's is re-anchored on
the parent when it launches), so the parent's landing spot in its frame is where the child
looks for it in its own.

Do not run grid_search, child_teleop, child_ball_test or cube_flight at the same time: they
also send setpoints.

For RViz, the whole mission (plan, routes, both drones, ball, landing spot) is published
as JSON on /coordinator/mission; viz_node draws it. Try it without hardware with
    ros2 launch opossum_rviz sim.launch.py

Start the mission:
    ros2 action send_goal /coordinator/mission opossum_interfaces/action/Mission "{child_id: 1}" --feedback
"""

import json
import math
import time
from dataclasses import fields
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
from mavros_msgs.msg import ExtendedState, State
from mavros_msgs.srv import CommandBool, CommandLong, SetMode

# Mission is our custom ROS action defined in Mission.action.
from opossum_interfaces.action import Mission

# The tag-guided platform landing flown with child_teleop (plain math, no ROS).
from opossum_teleop.docking import DockParams, Docking

# Frame math, route planning and command helpers (shared with the simulator).
from opossum_gcs.drone_utils import *

from opossum_gcs.geometry import yaw_to_quaternion


PARENT = 'parent'
CHILD = 'child'

# Steer only from positions newer than this; otherwise keep sending the last setpoint.
CONTROL_TIMEOUT = 0.5

# Ball detections further than this outside the search area are ignored.
BALL_MARGIN = 1.0

# Docking loop period (s).
DOCK_PERIOD = 0.1


class Coordinator(Node):
    def __init__(self):
        # Initializes the ROS node. Every parameter in the params file (the coordinator section of
        # config/gcs.yaml) is declared automatically; the code has no defaults of its own.
        super().__init__('coordinator', automatically_declare_parameters_from_overrides=True)

        # Allow telemetry and control callbacks to run while the mission is waiting.
        self.group = ReentrantCallbackGroup()

        # Protect mission reservation and release from overlapping goal requests.
        self.lock = Lock()

        # Track the current mission.
        self.phase = 'IDLE'
        self.active_child = None
        self.reserved = False

        # Parameters: all from gcs.yaml (coordinator section); a missing one stops the node.
        p = self.param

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

        self.mission_mode = p('mission_mode')
        if self.mission_mode not in ('map', 'search'):
            raise ValueError("mission_mode must be 'map' or 'search'")

        self.lane_spacing = p('lane_spacing')
        self.lane_gap = p('lane_gap')
        self.min_separation = p('min_separation')
        self.child_search_height = p('child_search_height')
        self.parent_search_height = p('parent_search_height')
        self.parent_launch_height = p('parent_launch_height')
        self.child_launch_clearance = p('child_launch_clearance')
        self.child_wait_offset = p('child_wait_offset')
        self.platform_height = p('platform_height')
        self.lookahead = p('lookahead')
        self.tolerance = p('waypoint_tolerance')
        self.child_takeoff_time = p('child_takeoff_time')
        self.leg_timeout = p('leg_timeout')
        self.search_timeout = p('search_timeout')
        self.land_timeout = p('land_timeout')
        self.confirm_detections = p('confirm_detections')
        self.confirm_window = p('confirm_window')

        # Parent e-stop before the child lands on it.
        self.parent_disarm_wait = p('parent_disarm_wait')
        self.estop_settle = p('estop_settle')
        self.ground_tolerance = p('ground_tolerance')

        # Child landing on the parent.
        self.dock_approach_height = p('dock_approach_height')
        self.dock_find_time = p('dock_find_time')
        self.dock_search_step = p('dock_search_step')
        self.dock_search_radius = p('dock_search_radius')
        self.dock_search_lookahead = p('dock_search_lookahead')

        if self.child_wait_offset < self.min_separation:
            raise ValueError('child_wait_offset must be at least min_separation: the child waits there while the parent lands')

        # The docking itself: any DockParams field as dock_<field>; the rest keep the flown defaults.
        self.dock_params = DockParams(**{
            f.name: self.get_parameter('dock_' + f.name).value if self.has_parameter('dock_' + f.name)
            else getattr(DockParams, f.name)
            for f in fields(DockParams)})

        # Parent telemetry from MAVROS, stored as North, East, Up.
        self.parent_local = None
        self.parent_heading = float('nan')   # radians clockwise from North
        self.parent_seen = 0.0
        self.parent_state = None             # latest mavros_msgs/State
        self.parent_landed_state = None      # mavros_msgs/ExtendedState.landed_state
        self.parent_landed_seen = 0.0

        # Child telemetry from its firmware.
        self.child_state = None
        self.child_seen = 0.0
        self.child_local = None
        self.child_position_seen = 0.0
        self.child_yaw = 0.0
        self.child_attitude_seen = 0.0

        # Platform centre from child_vision, in the child's local frame (North, East).
        self.platform = None
        self.platform_seen = 0.0

        self.reset_mission()

        # create_publisher sends messages and create_subscription receives them through callbacks.
        child = f'drone_{self.child_id}'

        # Existing ESP32 firmware topics.
        self.command_pub = self.create_publisher(String, f'/gcs/{child}/command', 10)
        self.control_pub = self.create_publisher(PoseStamped, f'/gcs/{child}/control', 10)
        self.create_subscription(String, f'/{child}/state', self.on_child_state, 10, callback_group=self.group)
        self.create_subscription(Vector3, f'/{child}/position', self.on_child_position, qos_profile_sensor_data, callback_group=self.group)
        self.create_subscription(Vector3, f'/{child}/attitude', self.on_child_attitude, qos_profile_sensor_data, callback_group=self.group)
        self.create_subscription(PoseStamped, f'/gcs/vision/{child}/platform', self.on_platform, 10, callback_group=self.group)

        # Parent PX4, through MAVROS on its Jetson.
        mavros = p('parent_mavros').rstrip('/')
        self.parent_setpoint_pub = self.create_publisher(PoseStamped, f'{mavros}/setpoint_position/local', 10)
        self.create_subscription(PoseStamped, f'{mavros}/local_position/pose', self.on_parent_pose, qos_profile_sensor_data, callback_group=self.group)
        self.create_subscription(State, f'{mavros}/state', self.on_parent_state, qos_profile_sensor_data, callback_group=self.group)
        self.create_subscription(ExtendedState, f'{mavros}/extended_state', self.on_parent_extended_state, qos_profile_sensor_data, callback_group=self.group)
        self.set_mode_client = self.create_client(SetMode, f'{mavros}/set_mode', callback_group=self.group)
        self.arming_client = self.create_client(CommandBool, f'{mavros}/cmd/arming', callback_group=self.group)
        self.command_client = self.create_client(CommandLong, f'{mavros}/cmd/command', callback_group=self.group)

        # Ball detections from either camera.
        ball = p('ball_topic')
        self.create_subscription(PoseStamped, f'/gcs/vision/{child}/{ball}', self.on_child_ball, 10, callback_group=self.group)
        self.create_subscription(PoseStamped, f'/gcs/vision/{p("parent_name")}/{ball}', self.on_parent_ball, 10, callback_group=self.group)

        # Publish the overall coordinator state, and the whole mission for RViz (viz_node).
        self.phase_pub = self.create_publisher(String, '/coordinator/state', 10)
        self.mission_pub = self.create_publisher(String, '/coordinator/mission', 10)

        self.action_server = ActionServer(self, Mission, '/coordinator/mission', execute_callback=self.execute_mission, goal_callback=self.accept_goal, cancel_callback=self.cancel_goal, callback_group=self.group)
        self.create_service(Trigger, '/coordinator/status', self.status_callback, callback_group=self.group)
        self.create_timer(1.0 / p('rate'), self.control_loop, callback_group=self.group)
        self.create_timer(0.5, self.publish_phase, callback_group=self.group)
        self.create_timer(0.1, self.publish_mission, callback_group=self.group)

        self.get_logger().info(
            f'Project Opossum coordinator initialized: {self.mission_mode} mode, parent MAVROS at '
            f'{mavros or "/"}, child drone_{self.child_id}')

    # A parameter from gcs.yaml. Missing: stop with a message saying where it belongs.
    def param(self, name):
        if not self.has_parameter(name):
            raise RuntimeError(
                f"Parameter '{name}' is missing. Add it to the coordinator section of config/gcs.yaml "
                "and start the coordinator with that file: ros2 launch opossum_gcs coordinator.launch.py")

        return self.get_parameter(name).value

    # Clear everything a previous mission left behind.
    def reset_mission(self):
        self.frame = {PARENT: None, CHILD: None}     # MissionFrame per drone
        self.plan = {PARENT: None, CHILD: None}      # (outbound, sweep) waypoints per drone
        self.route = {PARENT: None, CHILD: None}     # waypoints a drone is flying now; None = not steering it
        self.setpoint = {PARENT: None, CHILD: None}  # last setpoint sent, mission frame
        self.yaw = {PARENT: 0.0, CHILD: 0.0}         # heading held in flight, radians in each local frame
        self.lead = {PARENT: self.lookahead, CHILD: self.lookahead}   # max setpoint distance ahead
        self.searching = {PARENT: False, CHILD: False}
        self.hits = {PARENT: [], CHILD: []}          # recent detection times per drone
        self.ball = None                              # (forward, right) in the mission frame once confirmed
        self.finder = None
        self.meet_point = None                        # (forward, right) where the child lands on the parent
        self.parent_offboard = False                  # stream offboard setpoints to the parent
        self.parent_flying = False
        self.child_flying = False
        self.child_direct = False                     # docking sets the child's setpoint itself
        self.check_separation = False
        self.child_launch_z = None                    # child's z when it armed on the hovering parent
        self.parent_estopped = False                  # parent down and disarmed: it must stay so
        self.child_cut = False                        # motors cut on purpose, on the platform
        self.landing = None                           # how the child came down: 'docked' or 'aside'

    # Receive parent telemetry. MAVROS is ENU: x East, y North, yaw counter-clockwise from East.
    def on_parent_pose(self, msg):
        position = msg.pose.position

        self.parent_local = enu_to_local(position.x, position.y, position.z)
        self.parent_heading = heading_from_enu(msg.pose.orientation)
        self.parent_seen = time.monotonic() # monotonic returns a clock value for measuring elapsed time.

    def on_parent_state(self, msg):
        self.parent_state = msg

    def on_parent_extended_state(self, msg):
        self.parent_landed_state = msg.landed_state
        self.parent_landed_seen = time.monotonic()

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

    def on_platform(self, msg):
        point = (msg.pose.position.x, msg.pose.position.y)

        if all(math.isfinite(v) for v in point):
            self.platform = point
            self.platform_seen = time.monotonic()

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

        # Something ball-coloured outside the field is not our ball.
        if not (x_min - BALL_MARGIN <= x <= x_max + BALL_MARGIN and y_min - BALL_MARGIN <= y <= y_max + BALL_MARGIN):
            return

        now = time.monotonic()
        self.hits[drone] = [t for t in self.hits[drone] if now - t <= self.confirm_window] + [now]

        if len(self.hits[drone]) < self.confirm_detections:
            return

        self.ball = (x, y)
        self.finder = drone

        # Mapping: mark it and keep sweeping.
        if self.mission_mode == 'map':
            self.get_logger().info(f'{drone} saw the ball: {x:.1f} m forward, {y:.1f} m right (marked; mapping goes on)')
            return

        # Searching: stop both sweeps where they are; the mission thread takes it from here.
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

        def points(drone, waypoints):
            return [[round(x, 3), round(y, 3), round(z + lift[drone], 3)] for x, y, z in waypoints]

        # The parent climbs to its launch hover carrying the child; the child climbs off it from there.
        launch = self.parent_launch_height
        takeoff = {
            PARENT: [(0.0, 0.0, 0.0), (0.0, 0.0, launch)],
            CHILD: [(0.0, 0.0, launch), (0.0, 0.0, launch + self.child_launch_clearance)],
        }

        drones = {}

        for drone in (PARENT, CHILD):
            local, _ = self.local_position(drone)
            route = self.route[drone]
            setpoint = self.setpoint[drone]
            outbound, sweep = plan[drone]
            steering = bool(route) or (drone == CHILD and self.child_direct)

            drones[drone] = {
                'position': points(drone, [frames[drone].to_mission(local)])[0],
                'plan': points(drone, takeoff[drone] + outbound + sweep),
                'route': points(drone, list(route)) if route else [],
                'setpoint': points(drone, [setpoint])[0] if steering and setpoint is not None else None,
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
            'mode': self.mission_mode,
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

    # The parent is down: PX4's land detector says so, or, without /extended_state, it is
    # within ground_tolerance of the height it took off from.
    def parent_on_ground(self):
        if self.fresh(self.parent_landed_seen):
            return self.parent_landed_state == ExtendedState.LANDED_STATE_ON_GROUND

        here = self.position(PARENT)

        return here is not None and here[2] <= self.ground_tolerance

    # A platform fix newer than `age` s.
    def platform_fresh(self, age):
        return self.platform is not None and time.monotonic() - self.platform_seen < age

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

    # The child's wait point: child_wait_offset to its side of the start, at its search height.
    def wait_point(self):
        return (0.0, self.child_side * self.child_wait_offset, self.child_search_height)

    # Runs at `rate`: steer both drones along their routes.
    def control_loop(self):
        for drone in (PARENT, CHILD):
            self.update_setpoint(drone)

        # PX4 leaves offboard mode if this stream stops, so it runs whenever the parent is ours.
        if self.parent_offboard:
            self.publish_parent_setpoint()

        # The firmware forwards setpoints straight to PX4 while 'armed' on the ground, so only send them in flight.
        if (self.route[CHILD] is not None or self.child_direct) and self.child_state == 'mission':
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

        self.setpoint[drone] = step_toward(here, route[0], self.lead[drone])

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
        response.message = (f'phase={self.phase}, mode={self.mission_mode}, ball={self.ball}, child={self.child_state}, '
                            f'parent_armed={self.parent_armed()}, ready={ready}')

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

        if self.child_state == 'killed' and not self.child_cut:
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

    # 1. Arm the parent in offboard mode and climb to its launch hover, carrying the child.
    def parent_takeoff(self, goal_handle):
        self.fly(PARENT, [(0.0, 0.0, self.parent_launch_height)])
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

        error = self.wait_until(goal_handle, lambda: self.route_done(PARENT), self.leg_timeout, 'parent takeoff')

        if error is not None:
            return error

        # A moment to settle before the child spins up on top of it.
        return self.pause(goal_handle, 2.0, 'parent hover')

    # 2. The parent holds its hover; the child arms on the platform and climbs straight up off it.
    def child_launch(self, goal_handle):
        if self.child_state != 'disarmed':
            return f'child is {self.child_state} on the platform, not disarmed'

        # The child sits on the parent, so it is where the parent is: anchor its mission frame there
        # (the firmware takes this point as home at COMMAND_ARM too). This also absorbs anything
        # its position did while it rode up.
        self.anchor_child_frame()

        # Its height reading on the hovering platform: the distance sensor still reads the platform
        # (~0). The launch climbs child_launch_clearance above that, like the firmware's own takeoff.
        self.child_launch_z = self.position(CHILD)[2]

        # COMMAND_ARM prepares the firmware, not physical PX4 arming.
        arm = retry(lambda: self.send(self.command_pub, 'COMMAND_ARM'), lambda: self.child_state == 'armed')
        error = self.wait_until(goal_handle, arm, 20.0, 'child firmware preparation')

        if error is not None:
            return error

        # MISSION_START arms PX4 and climbs off the platform; the firmware follows our setpoints after that.
        start = retry(lambda: self.send(self.command_pub, 'COMMAND_MISSION_START'), lambda: self.child_state == 'mission')
        error = self.wait_until(goal_handle, start, 20.0, 'child mission start')

        if error is not None:
            return error

        self.child_flying = True
        started = time.monotonic()
        self.fly(CHILD, [(0.0, 0.0, self.child_launch_z + self.child_launch_clearance)])

        airborne = lambda: time.monotonic() - started >= self.child_takeoff_time and self.route_done(CHILD)

        return self.wait_until(goal_handle, airborne, self.leg_timeout, 'child launch')

    # Move the child's mission frame (keeping its heading and height origin) so that the child is
    # at the parent's horizontal position now.
    def anchor_child_frame(self):
        px, py, _ = self.position(PARENT)
        cx, cy, _ = self.position(CHILD)
        old = self.frame[CHILD]
        north, east = self.child_local[0], self.child_local[1]
        self.frame[CHILD] = MissionFrame((north - (px * old.cos - py * old.sin),
                                          east - (px * old.sin + py * old.cos), old.up), old.heading)
        self.get_logger().info(f'Child frame anchored on the parent: moved {math.hypot(cx - px, cy - py):.2f} m')

    # 3. Child flies sideways to its outer lane, then starts its sweep.
    def child_outbound(self, goal_handle):
        outbound, sweep = self.plan[CHILD]
        self.fly(CHILD, outbound)

        error = self.wait_until(goal_handle, lambda: self.route_done(CHILD), self.leg_timeout, 'child outbound')

        if error is None:
            self.fly(CHILD, sweep)
            self.searching[CHILD] = True

        return error

    # 4. Parent flies sideways to its outer lane, then starts its sweep (unless the child already found the ball).
    def parent_outbound(self, goal_handle):
        error = self.wait_until(goal_handle, lambda: (self.separation() or 0.0) >= self.min_separation,
                                self.leg_timeout, 'child clear of the parent')

        if error is not None:
            return error

        # From here until the parent lands, the drones must stay apart.
        self.check_separation = True

        outbound, sweep = self.plan[PARENT]
        self.fly(PARENT, outbound)

        stopped = lambda: self.ball is not None and self.mission_mode == 'search'
        error = self.wait_until(goal_handle, lambda: self.route_done(PARENT) or stopped(), self.leg_timeout, 'parent outbound')

        if error is None and not stopped():
            self.fly(PARENT, sweep)
            self.searching[PARENT] = True

        return error

    # 5. Wait until both sweeps are done (or the ball is found in search mode), or search_timeout runs out.
    def search(self, goal_handle):
        started = time.monotonic()

        def finished():
            if self.ball is not None and self.mission_mode == 'search':
                return True

            if self.route_done(PARENT) and self.route_done(CHILD):
                return True

            return time.monotonic() - started >= self.search_timeout

        error = self.wait_until(goal_handle, finished, None, 'search')

        self.searching[PARENT] = False
        self.searching[CHILD] = False

        if error is None:
            if not (self.route_done(PARENT) and self.route_done(CHILD)) and not (self.ball is not None and self.mission_mode == 'search'):
                self.get_logger().warn('search_timeout reached: going home with the sweeps unfinished')

            if self.mission_mode == 'search' and self.ball is None:
                self.get_logger().warn('Ball not found')

        return error

    # 6. Child to its wait point (clear of the start), then the parent back over the start.
    def return_home(self, goal_handle):
        self.hold(PARENT)
        self.fly(CHILD, [self.wait_point()])

        error = self.wait_until(goal_handle, lambda: self.route_done(CHILD), self.leg_timeout, 'child to its wait point')

        if error is not None:
            return error

        _, _, z = self.position(PARENT)
        self.fly(PARENT, [(0.0, 0.0, max(z, self.parent_launch_height))])

        return self.wait_until(goal_handle, lambda: self.route_done(PARENT), self.leg_timeout, 'parent return')

    # PX4 land mode where the parent is, then stop the offboard stream.
    def land_parent(self, goal_handle):
        self.parent_flying = False

        landing = lambda: not self.parent_armed() or self.parent_mode() == 'AUTO.LAND'
        land = retry(lambda: parent_set_mode(self, 'AUTO.LAND'), landing, 0.5)
        error = self.wait_until(goal_handle, land, 5.0, 'parent land command')

        self.parent_offboard = False
        self.route[PARENT] = None

        return error

    # 7 + 8. Land the parent over the start, then make sure it is down and disarmed: force-disarm
    # it if PX4 has not disarmed it parent_disarm_wait s after touchdown. Never in the air.
    def land_and_estop_parent(self, goal_handle):
        self.check_separation = False
        self.set_phase('PARENT_LANDING')

        error = self.land_parent(goal_handle)

        if error is not None:
            return error

        error = self.wait_until(goal_handle, lambda: not self.parent_armed() or self.parent_on_ground(),
                                self.land_timeout, 'parent touchdown')

        if error is not None:
            return error

        self.set_phase('PARENT_ESTOP')

        deadline = time.monotonic() + self.parent_disarm_wait
        error = self.wait_until(goal_handle, lambda: not self.parent_armed() or time.monotonic() >= deadline,
                                None, 'PX4 disarming the parent')

        if error is not None:
            return error

        if self.parent_armed():
            # Touchdown was seen above; check again right before cutting the motors.
            if not self.parent_on_ground():
                return 'parent not on the ground: not force-disarming it'

            self.get_logger().warn(f'Parent still armed {self.parent_disarm_wait:.0f} s after touchdown: E-STOP (force disarm)')
            kill = retry(lambda: parent_force_disarm(self), lambda: not self.parent_armed(), 0.5)
            error = self.wait_until(goal_handle, kill, 5.0, 'parent e-stop')

            if error is not None:
                return error

        # It has to stay disarmed: from here on, arming again aborts the child's landing.
        self.parent_estopped = True
        error = self.pause(goal_handle, self.estop_settle, 'parent staying disarmed')

        if error is None:
            self.get_logger().info('Parent down and disarmed: the child may land on it')

        return error

    # True when the parent has armed again since its e-stop.
    def parent_rearmed(self):
        return self.parent_estopped and self.parent_armed()

    # 9. Child over the parent at its search height, then down to dock_approach_height above the platform.
    def child_approach(self, goal_handle):
        x, y, _ = self.position(PARENT)
        self.meet_point = (x, y)

        _, _, z = self.position(CHILD)
        transit = max(z, self.child_search_height)

        self.fly(CHILD, [(x, y, transit), (x, y, self.dock_approach_height)])

        error = self.wait_until(goal_handle, lambda: self.route_done(CHILD) or self.parent_rearmed(),
                                self.leg_timeout, 'child over the parent')

        if error is None and self.parent_rearmed():
            return 'parent armed again'

        return error

    # 10. Wait for a platform fix; if none comes, spiral slowly around the expected point.
    # Returns (error, found).
    def find_platform(self, goal_handle):
        found = lambda: self.platform_fresh(self.dock_params.fresh_age)
        stop = lambda: found() or self.parent_rearmed()

        deadline = time.monotonic() + self.dock_find_time
        error = self.wait_until(goal_handle, lambda: stop() or time.monotonic() >= deadline, None, 'platform fix')

        if error is not None or found() or self.parent_rearmed():
            return error, found()

        x, y = self.meet_point
        spiral = square_spiral((x, y), self.dock_search_step, self.dock_search_radius)
        self.get_logger().warn(f'No platform fix over the landing spot: searching {len(spiral)} points '
                               f'out to {self.dock_search_radius:.1f} m')

        self.lead[CHILD] = self.dock_search_lookahead
        self.fly(CHILD, [(px, py, self.dock_approach_height) for px, py in spiral])

        error = self.wait_until(goal_handle, lambda: stop() or self.route_done(CHILD),
                                self.leg_timeout + 4.0 * len(spiral), 'platform search')

        self.lead[CHILD] = self.lookahead

        if error is None and found():
            self.hold(CHILD)

        return error, found()

    # 11. Tag-guided landing on the platform. Returns (error, docked).
    def dock_child(self, goal_handle):
        docked_up = self.frame[CHILD].up     # the child's local Up resting on the platform at the start
        frame = self.frame[CHILD]

        docking = Docking(frame.to_local(self.position(CHILD)), docked_up, self.dock_params)
        self.route[CHILD] = None
        self.setpoint[CHILD] = frame.to_mission(tuple(docking.setpoint))
        self.child_direct = True

        last = time.monotonic()
        said = 0.0

        try:
            while rclpy.ok():
                error = self.check_safety(goal_handle)

                if error is not None:
                    return error, False

                if self.parent_rearmed():
                    self.get_logger().error('Parent armed again during the platform landing: aborting it')
                    return None, False

                now = time.monotonic()
                dt, last = now - last, now

                # Stale position: hold the setpoint rather than steer from an old fix.
                if now - self.child_position_seen > CONTROL_TIMEOUT:
                    time.sleep(DOCK_PERIOD)
                    continue

                age = now - self.platform_seen if self.platform is not None else math.inf
                action, status = docking.step(dt, self.child_local, self.platform, age)
                self.setpoint[CHILD] = frame.to_mission(tuple(docking.setpoint))

                if now - said >= 1.0:
                    self.get_logger().info(f'Platform landing: {status}')
                    said = now

                    feedback = Mission.Feedback()
                    feedback.phase = self.phase
                    feedback.detail = status
                    goal_handle.publish_feedback(feedback)

                if action == 'cut':
                    self.get_logger().info(f'On the platform ({status}): motors off')
                    break

                if action == 'timeout':
                    self.get_logger().error(f'Platform landing: {status}')
                    return None, False

                time.sleep(DOCK_PERIOD)
            else:
                return 'ROS shutdown', False

            # Cut the motors: a plain disarm is refused while PX4 thinks it is flying.
            self.child_flying = False
            self.child_cut = True
            self.child_direct = False
            self.send(self.command_pub, 'COMMAND_KILL')
            kill = retry(lambda: self.send(self.command_pub, 'COMMAND_KILL'), lambda: self.child_state == 'killed', 0.2)
            error = self.wait_until(goal_handle, kill, 3.0, 'child motors off')

            if error is not None:
                return error, True

            # Back to disarmed, ready for the next mission (and child_slam closes its flight log).
            error = self.pause(goal_handle, 2.0, 'child settling on the platform')

            if error is None:
                disarm = retry(lambda: self.send(self.command_pub, 'COMMAND_DISARM'), lambda: self.child_state == 'disarmed')
                self.wait_until(goal_handle, disarm, 5.0, 'child disarm')

            return None, True

        finally:
            self.child_direct = False

    # Not on the platform: climb back up, fly to the wait point and land there.
    def land_child_aside(self, goal_handle, reason):
        self.get_logger().warn(f'Child landing on the parent abandoned ({reason}): landing at its wait point')
        self.set_phase('CHILD_LANDING_ASIDE')

        self.child_direct = False
        self.lead[CHILD] = self.lookahead

        x, y, z = self.position(CHILD)
        wait = self.wait_point()
        self.fly(CHILD, [(x, y, max(z, self.dock_approach_height + 0.5)), (wait[0], wait[1], max(z, self.dock_approach_height + 0.5)), wait])

        error = self.wait_until(goal_handle, lambda: self.route_done(CHILD), self.leg_timeout, 'child to its wait point')

        if error is not None:
            return error

        error = self.land_child(goal_handle)

        if error is not None:
            return error

        deadline = time.monotonic() + self.land_timeout

        return self.wait_until(goal_handle, lambda: self.child_state == 'disarmed' or time.monotonic() >= deadline, None, 'child landing')

    # Firmware ELAND: PX4 land mode where the child is.
    def land_child(self, goal_handle):
        self.child_flying = False

        landing = lambda: self.child_state in ('landing', 'disarmed')
        land = retry(lambda: self.send(self.command_pub, 'COMMAND_ELAND'), landing)
        error = self.wait_until(goal_handle, land, 5.0, 'child land command')

        self.route[CHILD] = None

        return error

    # 9-11: the child comes down on the parent, or next to it if that fails. Returns an error or None.
    def child_land_on_parent(self, goal_handle):
        self.set_phase('CHILD_APPROACH')
        error = self.child_approach(goal_handle)

        if error == 'parent armed again':
            return self.land_child_aside(goal_handle, error)

        if error is not None:
            return error

        self.set_phase('CHILD_FIND_PLATFORM')
        error, found = self.find_platform(goal_handle)

        if error is not None:
            return error

        if self.parent_rearmed():
            return self.land_child_aside(goal_handle, 'parent armed again')

        if not found:
            return self.land_child_aside(goal_handle, 'platform tags not seen')

        self.set_phase('CHILD_DOCKING')
        error, docked = self.dock_child(goal_handle)

        if error is not None:
            return error

        if not docked:
            return self.land_child_aside(goal_handle, 'parent armed again' if self.parent_rearmed() else 'platform landing failed')

        self.landing = 'docked'

        return None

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

            # The parent takes off carrying the child, then the child launches from it in the air.
            self.set_phase('PARENT_TAKEOFF')
            error = self.parent_takeoff(goal_handle)

            if error is None:
                self.set_phase('CHILD_LAUNCH')
                error = self.child_launch(goal_handle)

            if error is None:
                self.set_phase('CHILD_OUTBOUND')
                error = self.child_outbound(goal_handle)

            if error is None:
                self.set_phase('PARENT_OUTBOUND')
                error = self.parent_outbound(goal_handle)

            # Both sweep their halves until the lanes run out (or the ball is found, in search mode).
            if error is None:
                self.set_phase('MAPPING' if self.mission_mode == 'map' else 'SEARCHING')
                error = self.search(goal_handle)

            if error is None:
                self.set_phase('RETURNING')
                error = self.return_home(goal_handle)

            # The parent lands and is made safe before the child comes near it.
            if error is None:
                error = self.land_and_estop_parent(goal_handle)

            if error is None:
                if self.landing is None:
                    self.landing = 'aside'
                error = self.child_land_on_parent(goal_handle)

        except Exception as exception:
            error = f'unexpected error: {exception!r}'

        try:
            ball = '' if self.ball is None else f'The {self.finder} saw the ball at {self.ball[0]:.1f} m forward, {self.ball[1]:.1f} m right. '

            if error is None and self.landing == 'docked':
                self.set_phase('COMPLETE')
                result.success = True
                result.message = f'{ball}Both sweeps flown; the parent landed and the child landed on it'
                # succeed marks the ROS action as successfully completed.
                goal_handle.succeed()

            elif error is None:
                self.set_phase('LANDED_ASIDE')
                result.success = False
                result.message = f'{ball}Both sweeps flown and both drones landed, but the child landed at its wait point, not on the parent'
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
            self.child_direct = False
            self.parent_offboard = False
            self.searching = {PARENT: False, CHILD: False}

            with self.lock:
                self.active_child = None
                self.reserved = False

    # Abort: a child flying near the parent first moves out to its wait point, then the parent
    # lands, then the child. A parent that has left offboard mode is left to its pilot or PX4 failsafe.
    def stop_mission(self, error):
        self.set_phase('ABORTING')
        self.get_logger().error(f'Aborting: {error}')

        if not rclpy.ok():
            return

        self.check_separation = False
        self.searching = {PARENT: False, CHILD: False}
        self.child_direct = False
        self.lead[CHILD] = self.lookahead

        # The child hovers while the parent lands, unless the child is the one in trouble.
        child_ok = self.child_state == 'mission' and self.fresh(self.child_position_seen)

        if child_ok:
            gap = self.separation()

            # Over or near the parent (launching, docking): get out from above it first.
            if gap is not None and gap < self.min_separation:
                x, y, z = self.position(CHILD)
                px, py, _ = self.position(PARENT)
                wait = (px, py + self.child_side * self.child_wait_offset, max(z, self.child_search_height))
                self.fly(CHILD, [(x, y, wait[2]), wait])
                self.get_logger().warn('Moving the child away from the parent before anything lands')
                self.wait_until(None, lambda: self.route_done(CHILD), self.leg_timeout, 'child clear of the parent')
            else:
                self.hold(CHILD)
        else:
            self.stop_child()

        if self.parent_in_offboard():
            self.land_parent(None)

        elif self.parent_armed() and not self.parent_estopped:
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
