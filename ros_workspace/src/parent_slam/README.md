# parent_slam: ground mosaic on the parent's Jetson

Runs the child's ground SLAM on the parent's downward RealSense. That SLAM is a planar ORB SLAM:
`opossum_gcs/ground_slam.py`, imported here rather than copied. The drone's own MAVROS pose
starts the map and keeps it level. The SLAM's keyframes are stitched into a top-down picture of
the ground (`opossum_gcs/mosaic.py`).

You get one mosaic per flight. Arming starts a new map. Disarming saves the mosaic to a new
file. So you can leave it running in the background and fly from QGroundControl; it only reads
from MAVROS and never sends anything to PX4.

## Files

Each flight writes three files to `~/opossum_mosaics/`, named after its takeoff time:

| File | Contents |
|---|---|
| `mosaic_2026-12-09_15-28-52.png` | the ground, north up, 1 cm per pixel, grey, lossless |
| `mosaic_2026-12-09_15-28-52_track.jpg` | the same with the flight path and a 1 m scale bar |
| `mosaic_2026-12-09_15-28-52.json` | where it is: metres per pixel, local North / East of the top-left pixel, the local frame's GPS origin (if MAVROS has one), flight length |

A pixel at (`row`, `column`) is at North = `top_left_north_m - row * metres_per_pixel` and
East = `top_left_east_m + column * metres_per_pixel`, in PX4's local frame.

While flying, it also rewrites the current flight's files every 30 s (`autosave_period`). A
crash or a pulled battery therefore loses at most the last 30 s. Stopping the node mid-flight
(Ctrl‑C) saves too. Arming and disarming without flying saves nothing.

Copy them to the laptop (the Jetson is `10.42.10.1` on its network; rsync only copies what is new):
```bash
rsync -av op@10.42.10.1:opossum_mosaics/ ./opossum_mosaics/
```

## Debug log and replay

Each flight also writes a debug log to `~/opossum_logs/flight_<takeoff time>/`:

| File | Contents |
|---|---|
| `frames/000001.png` … | every frame the SLAM processed, lossless |
| `frames.jsonl` | per frame: capture time, the MAVROS pose and prior it was given, its result (state, pose, matches, map size, keyframe), time taken |
| `poses.jsonl` | every MAVROS pose as it arrived |
| `events.jsonl` | arming and mode changes, SLAM state changes, loop closures, saves, warnings |
| `meta.json` | settings, camera calibration and mount, code version |
| `map.npz` | the landmark map at the end |

It is about 3 MB per second of flight; images stop at 3 GB a flight (`log_max_mb`). The files
are pushed to disk every 2 s, so a pulled battery loses only the last few seconds.

`replay` reads a log on the laptop, without ROS:
```bash
rsync -av op@10.42.10.1:opossum_logs/ ~/opossum_logs/
R=ros_workspace/src/parent_slam/parent_slam/replay.py     # or: ros2 run parent_slam replay
python3 $R ~/opossum_logs/flight_<time>                    # what happened, and what looks wrong
python3 $R ~/opossum_logs/flight_<time> --mosaic ~/m --align         # rebuild the mosaic, north up
python3 $R ~/opossum_logs/flight_<time> --video ~/m.mp4 --align      # video of it being stitched
python3 $R ~/opossum_logs/flight_<time> --rerun --set n_features=1200  # try other SLAM settings
python3 $R ~/opossum_logs/flight_<time> --csv ~/frames.csv           # one row per frame
```
- `--mosaic` and `--video` paint every frame that has both an image and a pose, at the pose
  the SLAM found on the drone. That works on a log that was cut short.
- `--align` turns and shifts the map onto PX4's GPS path. The SLAM takes its starting heading
  from PX4; if the compass was off at takeoff, the whole map is turned by that error.
- `--rerun` matches the drone to within a few cm. It is exact only with the Jetson's OpenCV
  version (4.5.4).

You need Python 3 with numpy and opencv-python.

## MAVROS pose rate

The SLAM needs `/mavros/local_position/pose` at camera rate. It uses that pose to start its map at
the right height and heading, and to keep it level. Check:
```bash
ros2 topic hz /mavros/local_position/pose      # want 30 or more; 0.5 means PX4 sends it every 2 s
```
On 2026-12-09 it came every 2.06 s. So only a quarter of frames had a pose, and the map started
from a pose up to 2 s old. PX4 decides how often it sends each message, link by link. In QGC,
Parameters:
- find the `MAV_<n>_CONFIG` that is the Jetson's serial port (for example `TELEM 2`);
- set that `MAV_<n>_MODE` to `Onboard`;
- set its port's baud rate (`SER_TEL2_BAUD`) to 921600, and use the same baud in MAVROS's
  `fcu_url`. At 57600, PX4 has to slow every message down.

Reboot PX4. Or ask for the rate from the Jetson (again after every PX4 reboot):
```bash
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 32, message_rate: 30.0}"
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 31, message_rate: 50.0}"
```
(32 is the position, 31 the attitude.)

## Install (on the Jetson)

You need ROS 2 with MAVROS (for `mavros_msgs`), Python 3.8 or newer, OpenCV 4.1 or newer
(`python3 -c "import cv2; print(cv2.__version__)"`) and numpy. It doesn't use `cv_bridge`, which
often clashes with the Jetson's own OpenCV.

The SLAM code lives in `opossum_gcs`, so build both packages. The code is on the `pi-child` branch.
```bash
cd ~/eecsc106a-final-project && git fetch && git checkout pi-child && git pull
cd ros_workspace
colcon build --packages-up-to parent_slam
source install/setup.bash
```
Change the first line to wherever the repo is on the Jetson. `--packages-up-to` builds
parent_slam and what it needs from this workspace: `opossum_gcs` (the SLAM code), and the two
small packages `opossum_gcs` depends on, `camera_bridge` and `opossum_interfaces`. It skips the
GCS-only packages.

## RealSense settings

It uses the left infrared camera (`/camera/camera/infra1/image_rect_raw`). That camera has a
global shutter, a wider view than the colour camera, and is already rectified.

- **Turn the IR emitter off.** Its dot pattern moves with the drone, and ORB would track the
  dots instead of the ground:
  ```bash
  ros2 param set /camera/camera depth_module.emitter_enabled 0
  ```
  or add `depth_module.emitter_enabled:=0` when launching the RealSense driver. Depth from the
  RealSense gets worse without the emitter, but nothing here uses depth.
- **640x480 is plenty.** On a Jetson Nano a frame takes several times longer than on a laptop
  (about 18 ms on a Mac), so expect roughly 5–10 frames a second. The node always skips to the
  newest frame. Set the profile with `depth_module.profile:=640x480x30`
  (`depth_module.infra_profile` on newer drivers).
- The infrared picture isn't what your eye sees: grass and leaves look bright.

## Run it in the background

```bash
tmux new -d -s slam 'ros2 launch parent_slam parent_slam.launch.py'
tmux attach -t slam              # watch it; Ctrl-b then d to leave it running
tmux send-keys -t slam C-c       # stop it (saves a flight in progress)
```
If you have no tmux:
`nohup ros2 launch parent_slam parent_slam.launch.py > ~/parent_slam.log 2>&1 &`.
Stop it with `pkill -INT -f parent_slam`.

What the log shows:
- `New flight (armed)` when you arm.
- `SLAM tracking` once the camera is above 0.3 m.
- Every 2 s: position, matched features, map size, time per frame, and how far the SLAM is from
  PX4's own estimate (`0.12 m from the EKF`).
- `Saved .../mosaic_....png` after you disarm.

## Check it on the first flight

- **Camera mount.** `camera_yaw_deg: 0.0` means the camera looks straight down with the top of
  the image toward the nose. Fly north and then east. `ros2 topic echo /parent_slam/pose` should
  move like `/mavros/local_position/pose` (x North, y East here; MAVROS's x is East). If the SLAM path is
  turned relative to PX4's, or "from the EKF" keeps growing as you fly, set `camera_yaw_deg` to
  how far the image top is turned clockwise from the nose. Then set `camera_offset` to the lens
  position.
- **Height.** The SLAM starts from PX4's local Up, minus `ground_height`, as the camera's height
  above the ground. That is right when PX4 started its local frame on the ground. The planar SLAM
  assumes the ground is flat.
- **Live view, from the GCS over Wi-Fi.** `ros2 run rqt_image_view rqt_image_view` and pick
  `/parent_slam/mosaic/compressed`. It is only rendered and sent while someone watches.
  `publish_debug_image: true` adds `/parent_slam/debug/compressed` (tracked features).

## Settings

All of them are in `config/parent_slam.yaml`:

| Setting | Default | |
|---|---|---|
| `mavros_namespace` | `/mavros` | as `ros2 run mavros mavros_node` on our Jetson; `''` if MAVROS runs at the root |
| `image_topic`, `camera_info_topic` | infra1 | `compressed: true` for a `CompressedImage` topic |
| `require_armed` | `true` | `false` maps all the time (carrying it by hand); disarms still start new files |
| `mosaic_dir` | `~/opossum_mosaics` | |
| `mosaic_resolution` | `0.01` | metres per pixel |
| `mosaic_max_px` | `4000` | largest side (40 m at 1 cm); ground beyond it is dropped |
| `mosaic_min_height` | `0.5` | frames from lower (takeoff, landing) are not painted |
| `autosave_period` | `30.0` | s; `0.0` saves only at disarm |
| `log_dir` | `~/opossum_logs` | debug log per flight; `''` for none |
| `log_images` | `true` | `false` logs text only |
| `log_max_mb` | `3000.0` | images stop at this size per flight |
| any `SlamParams` field | the child's | e.g. `n_features` (800 here, for the Nano) |

## Topics

| Topic | Type | |
|---|---|---|
| in: `/camera/camera/infra1/image_rect_raw`, `.../camera_info` | `Image`, `CameraInfo` | |
| in: `/mavros/local_position/pose` | `PoseStamped` | starts the map, keeps its tilt and scale honest |
| in: `/mavros/state` | `mavros_msgs/State` | arm: new flight; disarm: save |
| in: `/mavros/global_position/gp_origin` | `geographic_msgs/GeoPointStamped` | written to the `.json` if present |
| out: `/parent_slam/pose`, `/path` | `PoseStamped`, `Path` | frame `parent/local`: x North, y East, z Up |
| out: `/parent_slam/state` | `String` | `idle`, `waiting`, `tracking`, `lost` |
| out: `/parent_slam/saved` | `String` | path of each mosaic saved at a disarm |
| out: `/parent_slam/mosaic/compressed` | `CompressedImage` | the mosaic so far, JPEG, every 2 s while watched |

## Cube flight (`cube_flight`)

`cube_flight` takes off, traces the edges of a cube, and lands, all through MAVROS. It is the
parent's version of the old `reciever/cube_mission.py`, which is in the git history from
before 2026‑12‑04 and flew the child through `child_link`. With `parent_slam` running, each
cube flight gives you its own mosaic.

```bash
ros2 run parent_slam cube_flight --dry-run      # prints the plan from where the drone sits
ros2 run parent_slam cube_flight                # asks for Enter, then flies
```

- **The cube** stands on the takeoff spot. Its first bottom corner is straight above the drone
  at 1.5 m (`--bottom`), and it extends 1 m (`--size`) forward and to the right of where the
  nose points (`--side left` for the left). The drone keeps that heading throughout.
- **The route.** By default it flies all 12 edges in 16 legs. Every corner joins three edges,
  so four of them have to be flown twice. `--route loop` is the old script's single loop
  through the 8 corners, which covers 8 of the 12 edges.
- **Flying.** Each edge is a straight line at 0.35 m/s (`--speed`). It waits 1 s at each
  corner (`--pause`). At the end it switches to AUTO.LAND over the takeoff spot.
- **Taking over:** switch modes in QGC or on the RC, for example to Position. The script sees
  the drone leave OFFBOARD and stops at once; it never fights you.
- **Ctrl‑C:** AUTO.LAND where it is.
- **It also lands where it is** if the position goes stale for 0.5 s, if the drone gets 1 m
  outside the cube (`--fence`), or if a corner isn't reached within 15 s of plan.
- **It refuses to start** if the drone is already armed or MAVROS isn't connected.
- **If PX4 won't go into OFFBOARD or arm**, QGC shows the reason. The usual ones are no
  position estimate (GPS) or no RC (`COM_RCL_EXCEPT`).
- **Not tested on the drone yet.** It was tested against a simulated PX4 (all 12 edges, both
  routes, takeover, Ctrl‑C, refused OFFBOARD). Start with `--dry-run`, then try a smaller cube
  in a clear area: `--size 0.5 --bottom 1.0`.

## Grid flight (`grid_flight`)

The parent-only grid search test: take off to 3 m, fly a 30 x 30 ft lawnmower forward and to
the right of the nose (6 lanes 1.83 m apart, at most `--spacing` 2 m, 0.5 m/s), come back over
the takeoff spot, AUTO.LAND. If PX4 hasn't disarmed it 5 s after it reports the drone on the
ground (`/mavros/extended_state`), it force-disarms it (`--disarm-wait`, `-1` = never). Same safety as
`cube_flight`: leaving OFFBOARD hands it to you, stale position / fence / missed waypoint lands
where it is, Ctrl-C lands where it is. About 2.8 min in the air.

```bash
ros2 run parent_slam grid_flight --dry-run      # the plan from where the drone sits
ros2 run parent_slam grid_flight                # asks for Enter, then flies
ros2 run parent_slam grid_flight --height 3.0 --size-ft 30 --spacing 2.0 --speed 0.5 --side left
```

Tested against the simulated PX4 of `opossum_gcs/sim_node` (MAVROS at the root), not on the drone
yet: start with `--dry-run`, then a smaller one, e.g. `--size-ft 15 --height 2.0`.

## Tests

```bash
cd ros_workspace/src/parent_slam && python3 -m pytest test
```
No ROS needed. The tests check:
- the MAVROS-to-camera pose and image decoding;
- file naming and saving, and that the `.json` puts a point on the ground where it really is;
- the cube routes;
- the debug log: writing it, reading one cut short by a power cut, dropping images when the
  disk falls behind;
- `replay`: the mosaic it rebuilds lands on the ground where it really is, `--align` finds a
  heading error, the report and the video.
