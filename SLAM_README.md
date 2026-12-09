# Child ground SLAM

Tracks the child's position from its downward camera alone, in a place with no
tags except the four on the parent's platform. It runs on the GCS
(`opossum_gcs/slam_node.py`, algorithm in `opossum_gcs/ground_slam.py`) and can feed
PX4's EKF2 through `child_link` and the child's Pi.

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

## Before flying

In `ros_workspace/src/opossum_gcs/config/gcs.yaml`, under `child_slam`:

| Parameter | Set it to |
|---|---|
| `platform_height` | Height of the platform top above the ground with the parent landed. **Measure it.** |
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
| `/gcs/vision/drone_1/slam/state` | `String` | `waiting`, `tracking` or `lost` |
| `/gcs/vision/drone_1/slam/mosaic` | `Image` | Top-down picture of the ground, once a second (see below) |
| `/gcs/drone_1/vision` | `PoseStamped` | Copy of the pose for `child_link` to send to PX4, only with `forward_to_px4: true` |

The map starts once all of these hold:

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

| Parameter | Default | |
|---|---|---|
| `publish_mosaic` | `true` | Publish `slam/mosaic` |
| `mosaic_resolution` | `0.005` | Metres per pixel (the Pi camera sees about 3 mm per pixel at 1 m) |
| `mosaic_max_px` | `4000` | Largest side, pixels (20 m at 5 mm). Ground beyond that is dropped. |
| `mosaic_publish_max_px` | `1500` | The published image is shrunk to fit this; the saved file is not |
| `mosaic_file` | `''` | If set, a PNG of the mosaic without overlays is written every 10 s while it changes, and at shutdown. The log gives its scale and where its top-left pixel is. |

Paint stays where it was put: a loop closure or a map restart does not move frames that
were painted from a drifted pose, so drift shows up as seams.

## Feeding PX4

`child_link` on the GCS and the relay on the child's Pi (`child/pi/opossum_mavlink.py`) do
three things:

- **Forward the pose.** `child_link` subscribes to `/gcs/drone_<ID>/vision` and sends each
  pose to PX4 as `VISION_POSITION_ESTIMATE`, stamped with its image's capture time (GCS clock).
- **Timestamp it.** The relay answers PX4's `TIMESYNC` requests in the GCS's clock, which it
  learns from `child_link`'s `SYSTEM_TIME`. It answers on the Pi because PX4 ignores replies
  that take over 10 ms, and a Wi-Fi round trip often does. PX4 can then date each pose to
  its image's capture time.
- **Signal jumps.** `child_link` bumps the reset counter after a gap of more than 1 s or a
  jump of more than 0.3 m. EKF2 then takes the new position instead of rejecting it.

`child_link`'s status line (every 5 s) shows `vision <n>/s, age <ms>, stale <dropped>`. The
relay's (`journalctl -fu opossum-mavlink` on the Pi) shows `timesync <replies>`.

1. Start `child_link` and set `forward_to_px4: true`.
2. Check the status lines:
   - `vision` should be about 20/s.
   - `age` is the capture-to-send latency.
   - `timesync` should appear on every relay line:
     - If it is missing, PX4 is not sending TIMESYNC on that port: set its `MAV_x_MODE`
       to Onboard.
     - If the relay answers but PX4 logs `RTT too high for timesync`, the TELEM link is too
       busy: set it to 921600 baud on both ends.
3. Set the PX4 parameters (PX4 1.14+ names):

| Parameter | Value |
|---|---|
| `EKF2_EV_CTRL` | 1 (horizontal position). Add 8 (yaw) only if the compass is unusable, and then turn off magnetometer fusion. |
| `EKF2_HGT_REF` | Range sensor (keep the rangefinder for height) |
| `EKF2_EV_DELAY` | 0 if `timesync` is rising; otherwise the `age` from the status line + ~20 ms |
| `EKF2_EVP_NOISE` | 0.05 m |
| `EKF2_EV_POS_X/Y/Z` | 0: the pose is already the flight controller's position |

Then check in a log that `vehicle_visual_odometry` follows `vehicle_local_position`
before flying on it. Without GPS, losing the SLAM (the state goes `lost`, or Wi-Fi
drops) leaves EKF2 without horizontal aiding. Have the RC failsafe ready.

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
shadow. Expect real numbers to be worse. Record a flight (`ros2 bag record
/drone_1/camera/image_raw/compressed /drone_1/position /drone_1/attitude`) and replay
it to tune.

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
