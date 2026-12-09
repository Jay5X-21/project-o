# Opossum

A parent drone carries a child drone on a docking platform on its back. Both run
PX4 with a companion computer and a downward camera:

| | Companion | Camera |
|---|---|---|
| Parent (`drone_1`) | Jetson Nano | RealSense D435i |
| Child (`drone_2`) | Raspberry Pi Zero 2 W | Raspberry Pi Camera v2 |

The platform has four 1.2 in ArUco markers (DICT_4X4_50) in a plus pattern around a
servo latch. The ground station (GCS) runs all vision and mission logic. The drones only
execute setpoints and stream telemetry and images.

## Repository layout

```text
.
├── README.md
├── CALIB_README.md
├── SLAM_README.md               # child ground SLAM: position from its camera, PX4 feed
├── child/pi/                    # the child's Raspberry Pi: camera stream + PX4 MAVLink relay (child/pi/README.md)
├── child/firmware/              # old ESP32-C6 micro-ROS firmware (unused, replaced by child_link + child/pi)
├── child/camera_firmware/       # old ESP32-S3 camera firmware (unused, replaced by child/pi)
└── ros_workspace/               # one colcon workspace
    ├── src/
    │   ├── child_link/          # the child's drone API on the GCS: its topics <-> MAVLink to its PX4
    │   ├── camera_bridge/       # the child's camera UDP stream -> /drone_<ID>/camera/...
    │   ├── opossum_gcs/         # GCS package
    │   │   ├── config/gcs.yaml          # every tunable parameter
    │   │   ├── launch/gcs.launch.py     # mission + parent_vision + child_vision
    │   │   └── opossum_gcs/
    │   │       ├── mission_node.py      # parent/child state machine
    │   │       ├── hop_test_node.py     # child-only takeoff / out-and-back / land-on-platform test
    │   │       ├── vision_node.py       # ArUco + ball -> poses in a drone's local frame (one per camera)
    │   │       ├── ball.py              # ball detection: pink blob (colour), YOLO model or round blob (grey)
    │   │       ├── slam_node.py         # child ground SLAM -> its position (SLAM_README.md)
    │   │       ├── ground_slam.py       # the SLAM itself (plain OpenCV, no ROS)
    │   │       ├── mosaic.py            # stitches SLAM keyframes into a top-down ground picture
    │   │       ├── drone.py             # DroneLink (drone API client) + Manhattan routing
    │   │       ├── aruco.py             # detection, single-marker and platform PnP
    │   │       └── geometry.py          # camera/body/local frame math
    │   ├── parent_slam/         # on the parent's Jetson: the same ground SLAM on its RealSense,
    │   │                        #   one ground mosaic saved per flight (parent_slam/README.md)
    │   └── lab6_capture/        # ROS node that captures calibration images
    └── tools/
        ├── calibration/         # offline camera calibration scripts (not a ROS package)
        ├── platform_test.py     # webcam test of the platform-centre estimate (no ROS)
        ├── ball_test.py         # tune the pink colour filter on the real ball (no ROS)
        ├── ball_yolo/           # the child's YOLO ball detector: dataset, training, ONNX export
        └── slam_sim.py          # simulated sortie to test the ground SLAM (no ROS)
```

## Running the GCS

```bash
cd ros_workspace
colcon build --symlink-install
source install/setup.bash
ros2 launch opossum_gcs gcs.launch.py

# when both drones report telemetry:
ros2 topic pub --once /gcs/mission/start std_msgs/msg/Empty
# at any time, land every flying drone where it is:
ros2 topic pub --once /gcs/mission/abort std_msgs/msg/Empty
# follow along:
ros2 topic echo /gcs/mission/state
```

### Child hop test

With the parent sitting on the ground and the child on the platform (latch open; this test
never touches it), the child takes off and climbs to `height` above the platform. It then flies
Manhattan legs out by `hop_offset` (default 1 m in x and 1 m in y) and back, and lands with the
same tag-guided landing as the full mission, with no PX4 land mode:

```bash
ros2 launch opossum_gcs hop_test.launch.py            # height:=0.5 for a lower hop
ros2 topic pub --once /gcs/mission/start std_msgs/msg/Empty
```

The child's annotated camera feed is on `/gcs/vision/drone_2/debug` (view it with `rqt_image_view`).

### Ball-search mission (coordinator)

`opossum_gcs/coordinator.py` flies the ball search: the child takes off from the parent's
platform and sweeps the left half of the 40 x 40 ft field, the parent (PX4 through MAVROS on
its Jetson) sweeps the right half, and when either camera finds the pink ball the parent comes
down low next to it with the child hovering above. Then the parent lands, then the child.
Its settings are the `coordinator` section of `config/gcs.yaml`; there are no defaults in the
code, so a parameter missing from the file stops the node with its name. Start the mission from
the RViz panel (START MISSION) or with:

```bash
ros2 launch opossum_gcs coordinator.launch.py
ros2 action send_goal /coordinator/mission opossum_interfaces/action/Mission "{child_id: 1}" --feedback
```

The ball comes from `vision_node` on `/gcs/vision/<d>/ball`, one node per camera
(`ros2 launch opossum_gcs vision.launch.py parent:=true`):

* **Parent** (`ball_detection: colour`): the RealSense colour image from `realsense2_camera`.
  The biggest pink blob is the ball. Tune the colour on the real ball with
  `python3 ros_workspace/tools/ball_test.py` and paste the printed lines into `parent_vision`.
* **Child** (`ball_detection: yolo`): a small YOLO model trained on the ball seen from above
  (`ball_model` in `child_vision`; needs `pip install onnxruntime` on the GCS), run on the grey
  version of the Pi camera's image. Detections of the wrong size for the child's height are
  dropped (`ball_size_tolerance`). Training and the two models:
  `ros_workspace/tools/ball_yolo/README.md`. `ball_detection: shape` is the older detector: a
  round blob (`ball_circularity`) of the ball's size; nothing else in view may be that round.

Either way the position is where the camera ray through the ball meets the ground, so each
drone's height and attitude must be right (`ground_height` in `gcs.yaml`).

The panel's E-LAND buttons put a drone in PX4 land mode where it is. KILL CHILD sends
`COMMAND_KILL`; KILL PARENT force-disarms the parent through MAVROS
(`MAV_CMD_COMPONENT_ARM_DISARM`, 21196). Both cut the motors in flight: the drone falls.

### Simulated mission in RViz

No drones needed: `sim_node` fakes the child (`child_link`), the parent's MAVROS and the ball, and the
real coordinator flies them. RViz shows the field, both search plans, the drones, their camera
footprints, the ball and the meeting point; press START MISSION in the Opossum panel.

```bash
ros2 launch opossum_rviz sim.launch.py                        # ball found by the parent
ros2 launch opossum_rviz sim.launch.py ball:='[4.0, -3.0]'    # ball on the child's side
ros2 launch opossum_rviz sim.launch.py ball:='[20.0, 0.0]'    # nothing found: both land apart
```

RESET SIM puts both drones back on the ground; NEW BALL moves the ball somewhere random.

### Child ball test

Checks the child's ball detection on its own. It starts `camera_bridge`, `child_vision` and
`child_ball_test`; settings are in `child_ball_test` in `gcs.yaml`.

```bash
# 1. Watch: never commands the drone. Power the child (props off), hold it over the ball.
ros2 launch opossum_gcs child_ball_test.launch.py
# 2. Fly: takes off where the child sits, sweeps search_box, hovers over the ball, lands beside it.
ros2 launch opossum_gcs child_ball_test.launch.py fly:=true
ros2 topic pub --once /gcs/child_ball_test/start std_msgs/msg/Empty
```

Once a second it prints the child's height and where it sees the ball relative to the drone.
With the camera right over the ball, forward and right should both be near 0. Move the ball
toward the nose and forward should grow; if not, fix `camera_yaw_deg`. In fly mode, it
reports the average detection offset while hovering over the ball, then sidesteps
`land_offset` and E-LANDs. A missed ball, a timeout, lost telemetry or Ctrl-C also E-LAND.
The panel's E-LAND / KILL CHILD stay live, and the test stops commanding the child once it
leaves mission state.

To rehearse fly mode with no drone, run `sim_node` instead of the camera:
`ros2 run opossum_gcs sim_node --ros-args -p ball:="[2.0, -0.5]"`, then launch with
`fly:=true bridge:=false vision:=false`.

## Mission

Every move is **Manhattan**: one axis at a time, climbing before horizontal moves and
descending after them. Only small vision corrections during the final descents are
sent as direct setpoints.

1. **Outbound.** With the latch locked, the parent arms, takes off and flies to
   `deploy_offset`. Then it lands. On the way, the parent's camera watches for the task
   marker and remembers it as a search hint.
2. **Release.** The latch unlocks and the child arms. The child's home is now the
   platform. It takes off to `child_cruise_height`.
3. **Sub task.** The child flies a lawnmower sweep over `search_box`. If the parent saw
   the marker, the sweep starts at that hint. When the child's camera sees marker 10, the
   child moves over it, descends to 5 in (`target_hover_height`) and holds for 5 s.
4. **Return.** The child flies back over its home and finds the platform markers. It
   aligns its position and yaw to the platform and descends while centred, only on
   fresh tag fixes, down to `blind_height` where the markers leave the frame. It covers
   the last few cm on the final tag fix with GCS setpoints. It disarms once it is resting
   on the platform (setpoint below it, height no longer changing), and the latch locks.
   PX4 land mode is never used for this landing. If the markers are never seen, the
   child does not land blind: it aborts.
5. **Home.** The parent takes off, flies back to its home and lands.

Each mission step has a timeout. Losing telemetry or a drone leaving flight aborts the
mission. An abort lands every flying drone in place using PX4 land mode. That is the only
time the child uses it. The parent still lands with PX4 land mode, since there are no tags
under it.

The parent lands to release and recover the child, so the child never takes off from or
lands on a moving platform. Releasing in flight is the natural next step, but the drone
API's takeoff altitude would then need to be relative to the arming point (it is
absolute today).

### Frames and assumptions

* Each drone works in its own PX4 local frame (x North, y East, z Up). The GCS never
  needs a shared frame for flight. The child returns to its recorded home and lands
  using the platform seen by its own camera.
* The child's height comes from its downward rangefinder. Its local z is height above
  whatever is below it, so the reading jumps by the platform height when it crosses
  the platform edge. Away from the platform it holds the same distance to the ground,
  so it physically sits lower by the platform height. Vision estimates snap to the new
  reference (`height_jump_reset`) instead of averaging across the jump. The landing
  descent stays over the platform, so it never mixes the two references.
* Only the parent-to-child search hint crosses frames. It assumes both PX4s share
  North/East axes (compass heading) and measures the offset while the drones are docked.
* Platform markers are ids `[front, right, back, left]` = `[0, 1, 2, 3]`. Each
  marker's rotation (clockwise from the nose, seen from above) is set in
  `platform_marker_rotations_deg`. Measure the rotations with
  `python3 ros_workspace/tools/platform_test.py` (hold the platform nose-up and press `p`). Their centres are `platform_marker_offset`
  from the latch. The task marker is id 10.
* Cameras point straight down with the top of the image toward the nose. If yours are
  mounted differently, set `camera_yaw_deg` and `camera_offset`.
* The vision nodes read raw `Image` (`image_raw`). If Wi-Fi can't keep up with the parent's
  RealSense, use its `/compressed` topic with `compressed: true`.

## What each companion computer must provide

The GCS talks to each drone through the topics below. `<d>` is `drone_1` for the parent
and `drone_2` for the child. The command, control and telemetry topics are those of
`child_link` (documented further down). For the child, `child_link` runs on the GCS and talks
MAVLink to PX4 through the child's Raspberry Pi, which also streams its camera
([child/pi/README.md](child/pi/README.md)).

| Direction | Topic | Type |
|---|---|---|
| GCS → drone | `/gcs/<d>/command` | `std_msgs/String` (`COMMAND_ARM`, `COMMAND_MISSION_START`, `COMMAND_ELAND`, ...) |
| GCS → drone | `/gcs/<d>/control` | `geometry_msgs/PoseStamped`, setpoint N, E, Up + yaw |
| GCS → child | `/gcs/<d>/velocity` | `geometry_msgs/Twist`, velocity N, E, Up + yaw rate (child_teleop's sticks) |
| GCS → parent | `/gcs/drone_1/latch` | `std_msgs/Bool`, `true` = servo locked (republished at 10 Hz) |
| drone → GCS | `/<d>/state`, `/<d>/position`, `/<d>/attitude` | see tables below |
| drone → GCS | `/<d>/camera/.../image_raw` + `camera_info` | `sensor_msgs/Image` (or `CompressedImage`), `CameraInfo` (topic names in `gcs.yaml`) |

The GCS publishes to these GCS-side topics:

| Topic | Type | Meaning |
|---|---|---|
| `/gcs/vision/<d>/platform` | `PoseStamped` | platform centre in `<d>`'s local frame, yaw = platform forward |
| `/gcs/vision/<d>/target` | `PoseStamped` | task marker centre in `<d>`'s local frame |
| `/gcs/vision/<d>/ball` | `PoseStamped` | ball centre in `<d>`'s local frame (what the coordinator searches for) |
| `/gcs/vision/<d>/debug` | `Image` | annotated camera frame |
| `/gcs/mission/state` | `String` | mission state |

# Child drone: Raspberry Pi Zero 2 W + Pi Camera v2

The child's Pi streams its camera and relays MAVLink between its PX4 and the GCS; setup,
wiring and PX4 parameters are in [child/pi/README.md](child/pi/README.md). It replaced two
ESP32 boards (a C6 running micro-ROS and an S3 camera); their old firmware is still in
`child/firmware` and `child/camera_firmware`, unused.

On the GCS, start the child's link (it replaces the micro-ROS agent) and the camera bridge:

```bash
python3 -m pip install --user pymavlink onnxruntime "numpy<2"   # once; numpy<2 keeps ROS's OpenCV and cv_bridge working
ros2 run child_link child_link             # /gcs/drone_1/... and /drone_1/... <-> MAVLink, UDP 14550
ros2 launch opossum_gcs vision.launch.py   # camera_bridge (UDP 5600) + child_vision + child_slam
```

## Manhattan distance controller (`reciever/manhattan_controller`)

Flies the child to a goal **one axis at a time** (path length = |dx| + |dy| + |dz|).
Default order is `auto`: climb first if the goal is higher, otherwise move X, then Y, and descend last.
Each setpoint is at most `lookahead` m ahead of the drone; PX4 does the actual position control.
Setpoints are only sent while `/drone_1/state` is `mission`, and stop if position telemetry goes stale.

```bash
ros2 run reciever manhattan_controller                      # defaults
ros2 run reciever manhattan_controller --ros-args -p axis_order:=xyz -p tolerance:=0.05 -p lookahead:=0.3

# after COMMAND_ARM + COMMAND_MISSION_START, send a goal (x north, y east, z up, metres):
ros2 topic pub --once /gcs/drone_1/manhattan_goal geometry_msgs/msg/PoseStamped "{pose: {position: {x: 1.0, y: 0.5, z: 1.2}}}"
ros2 topic echo /gcs/drone_1/manhattan_status               # moving_x / moving_y / moving_z / arrived ...
```

| Parameter | Default | Meaning |
|---|---|---|
| `drone_name` | `drone_1` | Topic prefix |
| `tolerance` | `0.10` | Per-axis "close enough" (m) |
| `lookahead` | `0.50` | Max distance of a setpoint from the drone (m) — limits speed |
| `axis_order` | `auto` | `auto` or any order of `xyz` |
| `rate` | `20.0` | Control loop (Hz) |
| `yaw` | `0.0` | Heading held during moves (rad, 0 = north) |
| `position_timeout` | `0.5` | Stop sending if no position for this long (s) |
| `require_mission_state` | `true` | Only send setpoints in `mission` state |
| `mission_start_delay` | `7.0` | Wait this long after entering `mission` (`child_link` arms PX4 and climbs to 1.5 m first) (s) |
| `goal_x/y/z` | unset | Optional goal at launch |

Logic tests (no ROS needed): `cd ros_workspace/gcs/src/reciever && python3 -m pytest test/`

## Drone API (`child_link`)

`child_link` (`ros_workspace/src/child_link`) is the child's drone API. It keeps the topics,
QoS and flight logic of the ESP32-C6 firmware it replaced, and sends them to PX4 as MAVLink
through the child's Pi. Its `drone_id` parameter (default 1) names every topic, so the topics
below use `/drone_1` and `/gcs/drone_1`.

Subscribers are best effort. Publishers are reliable, except `/position`, which is best effort.

### GCS-to-Drone Subscribers

| Topic | Message type | Purpose |
|---|---|---|
| `/gcs/drone_1/command` | `std_msgs/msg/String` | Flight-state and mission commands |
| `/gcs/drone_1/config` | `std_msgs/msg/String` | Select the flight control source |
| `/gcs/drone_1/control` | `geometry_msgs/msg/PoseStamped` | Position setpoint and optional yaw |
| `/gcs/drone_1/velocity` | `geometry_msgs/msg/Twist` | Velocity and yaw rate setpoint (in flight only) |

#### `/gcs/drone_1/command`

The payload is a case-sensitive command string. Leading and trailing whitespace, tabs, and newlines are removed.

| Payload | Effect |
|---|---|
| `COMMAND_ARM` | Captures the current PX4 local position as the home position, enters `armed`, immediately publishes state, and starts pre-arm position streaming |
| `COMMAND_DISARM` | Stops pre-arm streaming, disarms PX4, and enters `disarmed` |
| `COMMAND_MISSION_START` | Starts the mission only when currently `armed` or `returning_home`; enters `mission` and runs the takeoff/hover/landing sequence |
| `COMMAND_RETURN_HOME` | Stops the active mission, enters `returning_home`, and flies to the captured home position |
| `COMMAND_ELAND` | Starts emergency landing behavior |
| `COMMAND_KILL` | Stops active flight tasks and sends the PX4 kill/disarm action, entering `killed` |

Unknown values are logged and ignored.

```bash
ros2 topic pub --once /gcs/drone_1/command std_msgs/msg/String "{data: 'COMMAND_ARM'}"
ros2 topic pub --once /gcs/drone_1/command std_msgs/msg/String "{data: 'COMMAND_MISSION_START'}"
ros2 topic pub --once /gcs/drone_1/command std_msgs/msg/String "{data: 'COMMAND_RETURN_HOME'}"
ros2 topic pub --once /gcs/drone_1/command std_msgs/msg/String "{data: 'COMMAND_DISARM'}"
```

#### `/gcs/drone_1/config`

| Payload | Effect |
|---|---|
| `CONFIG_SOURCE_RC` | Disables GCS control forwarding and switches PX4 to stabilized mode so the RC transmitter controls the drone |
| `CONFIG_SOURCE_GCS` | Enables GCS control forwarding and switches PX4 to offboard mode |

```bash
ros2 topic pub --once /gcs/drone_1/config std_msgs/msg/String "{data: 'CONFIG_SOURCE_RC'}"
ros2 topic pub --once /gcs/drone_1/config std_msgs/msg/String "{data: 'CONFIG_SOURCE_GCS'}"
```

Unknown values are logged and ignored.

#### `/gcs/drone_1/control`

The message is a target position and attitude expressed as:

- `pose.position.x`: horizontal local-frame X position in metres
- `pose.position.y`: horizontal local-frame Y position in metres
- `pose.position.z`: altitude in metres, positive upward
- `pose.orientation`: quaternion used to extract a Z-axis yaw angle
- `yaw`: 0 radians faces north; positive yaw is clockwise in the NED convention

`child_link` stores the latest setpoint and converts altitude to PX4 NED as `z_ned = -position.z`. While GCS control is active and the drone is `armed`, the position is forwarded immediately to PX4. During a mission, the latest setpoint and yaw are streamed to PX4 at 20 Hz. Setpoint data is not reused across missions; mission start clears it.

Example:

```bash
ros2 topic pub -r 10 /gcs/drone_1/control geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 0.0, z: 1.5}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

#### `/gcs/drone_1/velocity`

A velocity setpoint, in the same local frame:

- `linear.x`, `linear.y`: North and East velocity in metres per second
- `linear.z`: vertical velocity in metres per second, positive upward
- `angular.z`: yaw rate in radians per second, positive clockwise (like PX4 yaw)

`child_link` uses it only in a mission after the climb. There it sends each message to PX4 at once, without waiting for the 20 Hz tick, and repeats the latest one at 20 Hz while it is fresh. A message older than 0.3 s (`velocity_timeout`) is stale: the drone then holds the position and yaw it has at that moment. When both `/control` and `/velocity` are being sent, the newer message counts. `child_teleop` flies the child this way; the coordinator still uses `/control`.

```bash
ros2 topic pub -r 20 /gcs/drone_1/velocity geometry_msgs/msg/Twist \
  "{linear: {x: 0.3, y: 0.0, z: 0.0}, angular: {z: 0.0}}"
```

### Drone-to-GCS Publishers

| Topic | Message type | Publish behavior | Payload |
|---|---|---|---|
| `/drone_1/state` | `std_msgs/msg/String` | Immediately on state change, and periodically every 2 seconds while the state remains unchanged | Current state name |
| `/drone_1/battery` | `std_msgs/msg/Int8` | Every 5 seconds | Battery remaining from 0–100, or `-1` while unknown |
| `/drone_1/attitude` | `geometry_msgs/msg/Vector3` | Each PX4 `ATTITUDE` (requested at 10 Hz, `attitude_rate_hz`) | Euler attitude angles in radians: roll, pitch, yaw |
| `/drone_1/position` | `geometry_msgs/msg/Vector3` | Each PX4 `LOCAL_POSITION_NED` (requested at 50 Hz, `position_rate_hz`) | Local position in metres with positive-up Z |
| `/drone_1/velocity` | `geometry_msgs/msg/Vector3` | With each position | Local velocity in metres per second |

#### `/drone_1/state`

Possible values are:

- `disarmed`
- `armed`
- `mission`
- `returning_home`
- `landing`
- `killed`

#### `/drone_1/battery`

The value comes from the PX4 `BATTERY_STATUS` MAVLink message. If no valid battery telemetry has been received, the initial value is `-1`.

#### `/drone_1/attitude`

This topic currently uses `geometry_msgs/msg/Vector3` rather than a quaternion:

- `x`: roll in radians
- `y`: pitch in radians
- `z`: yaw in radians

#### `/drone_1/position`

Position is derived from PX4 `LOCAL_POSITION_NED` and converted to positive-up Z:

- `x`: PX4 NED X in metres
- `y`: PX4 NED Y in metres
- `z`: `-lpos.z`, so altitude is positive upward

#### `/drone_1/velocity`

Velocity comes directly from PX4 `LOCAL_POSITION_NED`:

- `x`: NED X velocity in metres per second
- `y`: NED Y velocity in metres per second
- `z`: NED Z velocity in metres per second

