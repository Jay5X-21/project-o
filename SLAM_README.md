# Child ground SLAM

Tracks the child's position from its downward camera alone, in a place with no
tags except the four on the parent's platform. It runs on the GCS
(`opossum_gcs/slam_node.py`, algorithm in `opossum_gcs/ground_slam.py`) and can feed
PX4's EKF2 through the child's C6 firmware.

## How it works

- **Flat ground.** A ground feature's 3D position is where its viewing ray meets the
  ground (z = 0). One camera is then enough: there is no triangulation, and the map has
  metric scale from the first frame.
- **Tracking.** Each frame: about 1000 ORB features spread over the image. They are
  matched against map landmarks projected from the predicted pose, and PnP + RANSAC
  gives the camera pose.
- **Gravity.** Roll and pitch are pulled toward the flight controller's
  (`/drone_1/attitude`, `tilt_gain`). A flat map on its own lets tilt drift, and every
  degree of tilt error is about 2 cm of position error at 1 m.
- **Mapping.** On keyframes, features that matched nothing become landmarks. If a
  feature's ray hits the platform top, the landmark goes there. If it lands on the
  parent's body (`parent_radius`), it is skipped. Keyframe heights are nudged toward the
  rangefinder to keep the scale honest.
- **Parent tags.** The map starts from a tag view during take-off. The tags give the
  height above the ground (rangefinder + `platform_height` is wrong over the parent) and
  fix where the platform is in the map.
  - Near the parent, the tags set the pose.
  - When they come back into view after a flight, they close the loop: the pose jumps to
    the tag fix and the drift is spread back over the landmarks made since.
  - The tags are only 3 cm. Their tilt from a full PnP is unreliable, so only their
    heading and position are used.
- **Recovery.** When lost, the frame is matched against every landmark nearby, or
  against the tags. Every 10 frames it is also checked against old landmarks only, which
  closes loops away from the parent.

The world frame is the child's PX4 local frame (N, E, Up) where the map started. The
heading comes from PX4's yaw at that moment.

It runs per flight, the way the parent's `parent_slam` does. A flight starts when
`/drone_1/state` leaves `disarmed` (`armed`, `mission`, `returning_home`, `landing`) and
ends at `disarmed` or `killed`. Each flight gets a new map, its own mosaic and its own
debug log, so one flight's drift never leaks into the next and every flight can be
replayed on a laptop afterwards.

## Before flying

In `ros_workspace/src/opossum_gcs/config/gcs.yaml`, under `child_slam`:

| Parameter | Set it to |
|---|---|
| `platform_height` | Height of the platform top above the ground with the parent landed. **Measure it.** |
| `parent_state_topic` | The parent's MAVROS state (`/mavros/state`): the tags are used only while the parent is disarmed, since the child launches off it in the air. `''`: always |
| `platform_half_size` | Half the width of the platform top |
| `parent_radius` | Radius around the platform centre covered by the parent's body |
| `camera_offset`, `camera_yaw_deg` | Same as `child_vision` |
| `platform_marker_*` | Same as `child_vision` |

Every field of `SlamParams` in `ground_slam.py` can be set there too.

## Running

```bash
ros2 launch opossum_gcs vision.launch.py              # bridge + child_vision + child_slam
rqt_image_view /gcs/vision/drone_1/slam/debug         # grey: features, green: tracked, blue: new landmarks
rqt_image_view /gcs/vision/drone_1/slam/mosaic        # the ground stitched into one picture
```

| Topic | Type | |
|---|---|---|
| `/gcs/vision/drone_1/slam/pose` | `PoseStamped` | Drone position (N, E, Up) and attitude, stamped at image capture |
| `/gcs/vision/drone_1/slam/path` | `nav_msgs/Path` | Trail for RViz |
| `/gcs/vision/drone_1/slam/map` | `PointCloud2` | Landmarks, once a second |
| `/gcs/vision/drone_1/slam/state` | `String` | `idle` (not flying), `waiting`, `tracking` or `lost` |
| `/gcs/vision/drone_1/slam/mosaic` | `Image` | This flight's top-down picture of the ground, once a second (see below) |
| `/gcs/vision/drone_1/slam/saved` | `String` | The mosaic file written at each flight's end |
| `/gcs/drone_1/vision` | `PoseStamped` | Copy of the pose for the firmware, only with `forward_to_px4: true` |

The SLAM is `idle` until the child is armed (bench without firmware:
`require_armed: false` maps all the time). The map then starts once all of these hold:

- the flight controller's telemetry is fresh;
- the camera is at least `init_min_height` (0.3 m) above the ground;
- the drone is tilted less than 15°;
- the platform tags are in view. Without them, it waits a second after they leave the
  view.

Fly a first take-off by hand and check that `slam/pose` follows the drone before you
let PX4 use it.

### The mosaic

The map itself is only landmark points. To see the ground, `mosaic.py` stitches each
keyframe into one top-down picture. Since the ground is taken as flat, a frame with a
known pose maps onto it by a homography. The picture is north up and east right, with
the path in blue, the drone in red, and a 1 m bar at the bottom left. Each ground
pixel keeps the view in which it was nearest the image centre.

Each flight's mosaic is saved on the GCS, named after the time the flight started:

| File | |
|---|---|
| `~/opossum_mosaics/drone_1/mosaic_<time>.png` | The ground, no overlays |
| `~/opossum_mosaics/drone_1/mosaic_<time>_track.jpg` | The same with the flight path and the drone |
| `~/opossum_mosaics/drone_1/mosaic_<time>.json` | Metres per pixel, the local N / E of the top-left pixel, flight length, map restarts, where the platform is |

They are written at disarm, every `autosave_period` while flying, and on Ctrl-C. Each
write goes to a temporary file that is put on disk before it replaces the old one, so a
crash or power cut leaves the last good mosaic, never an empty one.

| Parameter | Default | |
|---|---|---|
| `mosaic_dir` | `~/opossum_mosaics/drone_1` | Where the mosaics go |
| `mosaic_min_height` | `0.3` | Only keyframes from at least this high are painted |
| `autosave_period` | `30` | Seconds between saves while flying (0 = only at the end) |
| `publish_mosaic` | `true` | Publish `slam/mosaic` |
| `mosaic_resolution` | `0.005` | Metres per pixel (the camera sees about 3 mm per pixel at 1 m) |
| `mosaic_max_px` | `4000` | Largest side, pixels (20 m at 5 mm; `gcs.yaml` sets 6000 = 30 m for the 20 m grid search). Ground beyond that is dropped. |
| `mosaic_publish_max_px` | `1500` | The published image is shrunk to fit this; the saved file is not |

Paint stays where it was put: a loop closure or a map restart does not move frames that
were painted from a drifted pose, so drift shows up as seams.

## Debug log and replay

Every flight also writes a debug log, `~/opossum_logs/drone_1/flight_<time>/`, with
everything the SLAM was given, so the flight can be looked into and the SLAM run again
on a laptop:

| File | |
|---|---|
| `meta.json` | Parameters, intrinsics, camera mount, tag layout, OpenCV version, git commit |
| `frames.jsonl` | One line per frame: the prior from `/position` and `/attitude`, the platform tag points, the SLAM's result, time taken, whether it was painted and forwarded to PX4 |
| `frames/000001.jpg`... | Each frame, the camera's own JPEG bytes as received (no re-encoding) |
| `poses.jsonl` | Every `/drone_1/position` and `/drone_1/attitude` message |
| `events.jsonl` | Child states, SLAM states, loop closures, saves, warnings |
| `map.npz` | The landmarks at the end of the flight |

The log is written by a background thread and pushed to disk every 2 s. If the disk is
too slow, images are dropped (the records go on), and they stop at `log_max_mb` per
flight. `log_dir: ''` turns the log off, `log_images: false` keeps only the records.

Copy the logs to a laptop and run the replay (no ROS needed, just Python with numpy and
OpenCV):

```bash
python3 ros_workspace/src/opossum_gcs/opossum_gcs/slam_replay.py ~/opossum_logs/drone_1/flight_<time>
#   or, where opossum_gcs is built:  ros2 run opossum_gcs slam_replay <folder>
  --mosaic out/m          # repaint the mosaic from the logged frames and poses (also from a cut-short log)
  --video out/flight.mp4  # the mosaic being painted, next to the camera
  --rerun                 # run the SLAM again with the logged priors and tags: should match exactly
  --rerun --set n_features=1500 --mosaic out/m2   # try a setting on real data
  --align                 # with --mosaic/--video: turn the path onto PX4's positions
  --csv out/frames.csv    # one row per frame
```

With no options it prints a report: the states over time, how often `/position` and
`/attitude` arrived (and any gap longer than `prior_timeout`), frame rate and time per
frame, how often the tags were seen and used, and how far the SLAM was from PX4.

## Grid search for mapping

`opossum_gcs/grid_search.py` flies the child slowly in a lawnmower over a box ahead and to
the right of where it starts, for a mosaic of the whole area: by default 20 m x 20 m at
2.5 m, 11 lanes 2 m apart (the camera sees about 4.3 x 3.2 m from 2.5 m, so lanes overlap
and the SLAM sees old ground on each pass), at 0.5 m/s: about 9 minutes in the air.

```bash
ros2 launch opossum_gcs grid_search.launch.py                 # + camera_bridge, child_vision, child_slam
ros2 topic pub --once /gcs/grid_search/start std_msgs/msg/Empty
```

Nothing flies until the start message. It then arms, takes off, climbs to `height`, flies
the lanes and E-LANDs at `land_spot` (1 m forward, 1 m right of the start). "Forward" is the
child's heading at the start (`north_up: true`: north and east). Stale telemetry,
`max_time` or Ctrl-C E-LAND it where it is; E-LAND / KILL from the RViz panel or the RC
always work, and the node stops commanding once the child leaves `mission`. Settings are
under `grid_search` in `gcs.yaml`. A plan longer than `max_time` (14 min; the firmware
lands itself at 15) is refused.

## Feeding PX4

The C6 firmware (`child/c6_firmware/main/main.c`) does three things:

- **Forwards the pose.** It subscribes to `/gcs/drone_<ID>/vision` and sends each pose
  to PX4 as `VISION_POSITION_ESTIMATE`.
- **Timestamps it.** The board syncs its clock with the micro-ROS agent and answers
  PX4's `TIMESYNC` requests. PX4 can then date each pose to its image's capture time.
- **Signals jumps.** It bumps the reset counter after a gap of more than 1 s or a jump
  of more than 0.3 m. EKF2 then takes the new position instead of rejecting it.

The serial status line shows `EV:<forwarded> age <ms> stale <dropped>|TS:<timesync replies>`.

1. Flash the firmware and set `forward_to_px4: true`.
2. Check the status line:
   - `EV` should count at about 20 Hz.
   - `age` is the capture-to-board latency.
   - `TS` should rise. If it stays 0, PX4 is not sending TIMESYNC on that port: set its
     `MAV_x_MODE` to Onboard.
3. Set the PX4 parameters (PX4 1.14+ names):

| Parameter | Value |
|---|---|
| `EKF2_EV_CTRL` | 1 (horizontal position). Add 8 (yaw) only if the compass is unusable, and then turn off magnetometer fusion. |
| `EKF2_HGT_REF` | Range sensor (keep the rangefinder for height) |
| `EKF2_EV_DELAY` | 0 if `TS` is rising; otherwise the `age` from the status line + ~20 ms |
| `EKF2_EVP_NOISE` | 0.05 m |
| `EKF2_EV_POS_X/Y/Z` | 0: the pose is already the flight controller's position |

Then check in a log that `vehicle_visual_odometry` follows `vehicle_local_position`
before flying on it. Without GPS, losing the SLAM (the state goes `lost`, or Wi-Fi
drops) leaves EKF2 without horizontal aiding. Have the RC failsafe ready.

If the firmware logs `Vision subscription failed`, the micro-ROS build allows too few
subscriptions. Raise `RMW_UXRCE_MAX_SUBSCRIPTIONS` in the micro-ROS component's
`colcon.meta` (it needs 4).

## Testing without flying

`ros_workspace/tools/slam_sim.py` renders what the child's camera sees on a sortie.
The scene is textured ground plus the platform and its tags from `gcs.yaml`, with
`childcalib.json` distortion, noise and JPEG. It runs the SLAM against a simulated
flight controller and prints the error against ground truth.

```bash
python3 ros_workspace/tools/slam_sim.py                 # full run (~15 s)
python3 ros_workspace/tools/slam_sim.py --show          # watch it
python3 ros_workspace/tools/slam_sim.py --plot out.png  # trajectory and error plot
python3 ros_workspace/tools/slam_sim.py --mosaic m.png  # the stitched ground
python3 ros_workspace/tools/slam_sim.py --set tilt_gain=0.1 --seed 3
```

On a 14 m sortie (take off, 3 × 2.4 m search box at 1.15 m, return, descend to
0.5 m), seeds 1–4 give 1–4 cm mean and 4–8 cm max horizontal error, under 1 cm in
height, at about 8 ms per frame. `--no-tags` shows why the tags matter at take-off.
Without them, the map starts over the parent from a rangefinder height measured to the
platform, and the error grows to tens of cm.

The sim is a best case: flat textured ground, no wind-blown grass, no motion blur, no
shadow. Expect real numbers to be worse. Every real flight leaves a debug log: tune on
those with `slam_replay --rerun --set` (above).

## Limits

- **Flat ground, static parent.** The ground near the flight must be roughly flat, and
  the parent must stay where it landed. Slopes bias the height and scale. Tall grass
  moving in prop wash gives few stable features below ~0.5 m.
- **Texture.** Bare concrete or uniform turf may not have enough corners. Watch
  `inliers` in the log: tracking fails below `min_inliers` (20).
- **Telemetry.** The tilt reference is the 10 Hz attitude topic, stamped on arrival.
  `tilt_gain` 0.1–0.3 averages out its latency; 1.0 follows it too closely.
- **No full bundle adjustment.** Drift on long flights away from the parent is only
  removed when the drone sees old landmarks or the tags again.
