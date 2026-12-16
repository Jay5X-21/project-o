# Dual-drone grid search: run it

Branch `dual-grid`. Two machines on the same network, sharing ROS topics:

| | Parent (Jetson, `ssh op@10.42.10.1`) | Child host (`ros2vm`) |
|---|---|---|
| Talks to | PX4 over its UART (MAVROS), the RealSense | the ESP32-C6 flight firmware (micro-ROS agent), the ESP32-S3 camera (UDP) |
| Runs | MAVROS, OpenVINS, RealSense, `parent_slam`, the **coordinator** | micro-ROS agent, `camera_bridge`, `child_vision`, `child_slam` |
| SLAM log | `~/opossum_logs/flight_<time>/`, `~/opossum_mosaics/` | `~/opossum_logs/drone_1/flight_<time>/`, `~/opossum_mosaics/drone_1/` |

The coordinator runs on the Jetson, so the parent's offboard setpoints and its e-stop never
cross Wi-Fi. The parent's SLAM reads the RealSense on the Jetson and writes its log there; no
image of the parent's ever leaves it. Don't start `parent_vision`
(`vision.launch.py parent:=true`) and don't open the parent's camera or
`/parent_slam/mosaic/compressed` in RViz/rqt on the other machine: those subscriptions are what
would pull the parent's frames over the network.

## The mission

1. The parent takes off carrying the child and hovers 1.5 m over its start.
2. The child launches off the platform (climbs 1.5 m above where it armed).
3. The child flies to the left half of the 40 x 40 ft field, the parent to the right half; both
   sweep their halves in lanes 1.5 m apart (child at 2.5 m, parent at 3.0 m).
4. The child waits 3 m to the left of the start; the parent flies back over the start and lands.
5. The parent must be down and disarmed: PX4 disarms it ~2 s after touchdown; if it is still
   armed 5 s after touchdown it is force-disarmed (e-stop). It must stay disarmed 2 s.
6. The child flies over it, comes down to 1 m above the platform, finds the tags (a slow square
   spiral out to 1.5 m if its position has drifted), and lands with the tag-guided landing of
   `child_teleop`'s Y button; the motors are cut a few cm above the platform.
   No tags, a timeout, or the parent arming again: it lands at its wait point instead.

Settings: `coordinator` in `ros_workspace/src/opossum_gcs/config/gcs.yaml`.

## The child's height

The child's Up is its downward distance sensor. Sitting on the platform it reads ~0, also with
the parent hovering, so the firmware's own takeoff (1.5 m) climbs 1.5 m above the platform;
when it slides off the parent the reading jumps to the height above the ground (~3.2 m) and
PX4 brings it down to the 2.5 m search height. Coming back over the landed parent the reading
drops by the parent's height, and the landing heights are above the platform. The coordinator's
child heights are all of this kind, so the flight firmware needs no change. When the child arms,
its mission frame is re-anchored on the parent's position (where it physically is).

The camera board (ESP32-S3) streams to `CONFIG_CAM_STREAM_DEST_IP`: that must be the child
host's address on this network.

## Once per code change: both machines

```bash
# Parent (Jetson)
cd ~/eecsc106a-final-project && git fetch && git checkout dual-grid && git pull
cd ros_workspace && colcon build --packages-up-to parent_slam && source install/local_setup.bash

# Child host
cd <your clone>/ && git fetch && git checkout dual-grid && git pull
cd ros_workspace && colcon build && source install/setup.bash
```

`--packages-up-to parent_slam` builds `parent_slam`, `opossum_gcs` (coordinator), `opossum_teleop`
(the platform landing), `opossum_interfaces` and `camera_bridge`.

Both machines: the same `ROS_DOMAIN_ID` (check `echo $ROS_DOMAIN_ID` on each), and
`ROS_LOCALHOST_ONLY` unset or 0.

## Every flight

### Parent (Jetson), in tmux

Each in its own session (Ctrl-b then d leaves it running; `tmux attach -t <name>` goes back).

```bash
# 1. Camera: infrared on, IR emitter off (the SLAM tracks the ground, not the dots), IMU on
tmux new -s cam
ros2 launch realsense2_camera rs_launch.py \
  enable_color:=false enable_depth:=false enable_infra1:=true enable_infra2:=true \
  depth_module.infra_profile:=640x480x30 depth_module.emitter_enabled:=0 \
  enable_gyro:=true enable_accel:=true accel_fps:=250 gyro_fps:=200 unite_imu_method:=2

# 2. MAVROS (skip if `ps -ef | grep -v grep | grep mavros` shows it running). The baud must match
#    PX4's TELEM port (SER_TEL2_BAUD); gcs_url is the QGC laptop's address on this network.
tmux new -s mavros
ros2 run mavros mavros_node --ros-args \
  -p fcu_url:=/dev/ttyTHS1:115200 -p gcs_url:=udp://@10.42.10.218:14550

# 3. OpenVINS, the way you start it for the parent's EKF2 (session `vins`), if you fly with it.

# 4. Ask PX4 for its position, attitude and landed state often enough. Required: by default
#    the position comes every ~2 s, and grid_flight / the coordinator need it within 0.5 s.
#    Again after every PX4 reboot.
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 32, message_rate: 30.0}"
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 31, message_rate: 50.0}"
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 245, message_rate: 5.0}"

# 5. Checks (MAVROS run like this puts everything under /mavros)
ros2 topic hz /mavros/local_position/pose           # ~30 (near 0.5: step 4 didn't take)
ros2 topic echo --once /mavros/state                # connected: true, armed: false
ros2 topic echo --once /mavros/extended_state       # landed_state: 1 (on the ground): the e-stop uses it
ros2 topic hz /camera/camera/infra1/image_rect_raw  # ~30

# 6. Parent SLAM: map, mosaic and debug log per flight, on the Jetson
tmux new -d -s slam 'ros2 launch parent_slam parent_slam.launch.py'

# 7. Coordinator
tmux new -s coord
ros2 launch opossum_gcs coordinator.launch.py
```

```bash
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 32, message_rate: 30.0}"
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 31, message_rate: 50.0}"
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 245, message_rate: 5.0}"

# 3. Restart parent_slam so it reads /mavros
tmux send-keys -t slam C-c      # wait until `tmux ls` no longer lists slam
tmux new -d -s slam 'ros2 launch parent_slam parent_slam.launch.py'
```

Stop everything afterwards (the SLAM saves a flight in progress):
```bash
tmux send-keys -t coord C-c; tmux send-keys -t slam C-c; tmux send-keys -t cam C-c; tmux send-keys -t mavros C-c
sync
```

```bash
ros2 run parent_slam grid_flight --height 5.0 --size-ft 20 --spacing 2.0 --speed 0.5 --side left
```

### Child host

```bash
# Terminal 1: micro-ROS agent for the flight firmware
cd ~/microros_ws && source install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

# Terminal 2: camera_bridge + child_vision (platform fixes) + child_slam (logs here)
ros2 launch opossum_gcs vision.launch.py

# Terminal 3: checks
ros2 topic echo --once /drone_1/state                         # disarmed
ros2 topic hz /drone_1/camera/image_raw/compressed            # the camera's frame rate
ros2 topic echo --once /mavros/state                          # the parent's MAVROS state reaches this machine
ros2 service call /coordinator/status std_srvs/srv/Trigger    # ... ready=yes
```

### Fly

Child on the platform, parent on the ground facing into the field, field clear.

```bash
ros2 action send_goal /coordinator/mission opossum_interfaces/action/Mission "{child_id: 1}" --feedback
```

From either machine. Ctrl-C there cancels the mission: the child moves out of the way, the
parent lands, then the child. Taking over the parent in QGC or on the RC (leaving OFFBOARD) also
aborts. Emergency for the child:
`ros2 topic pub --once /gcs/drone_1/command std_msgs/msg/String "{data: COMMAND_KILL}"`.

`child_slam` starts its log when the child arms and closes it at the disarm after landing;
`parent_slam` does the same with the parent. With `parent_state_topic: /mavros/state`, the child's
SLAM ignores the platform tags while the parent is armed (they'd be in the air at the launch).

### After

```bash
# On the Mac
rsync -av op@10.42.10.1:opossum_logs/ ~/opossum_logs/parent/
rsync -av op@10.42.10.1:opossum_mosaics/ ~/opossum_mosaics/parent/
rsync -av <child host>:opossum_logs/drone_1/ ~/opossum_logs/drone_1/
rsync -av <child host>:opossum_mosaics/drone_1/ ~/opossum_mosaics/drone_1/
```

## Parent alone: grid test

3 m, 30 x 30 ft to the right of the nose, lanes at most 2 m apart (6 lanes 1.83 m apart),
0.5 m/s, back over the takeoff spot, AUTO.LAND, e-stop if PX4 hasn't disarmed 5 s after
touchdown. About 2.8 min in the air. On the Jetson, with sessions 1-6 above running (`cam`,
`mavros`, OpenVINS, the rates, `slam`; no coordinator):

```bash
ros2 run parent_slam grid_flight --dry-run     # the plan from where it sits
ros2 run parent_slam grid_flight               # Enter to take off
```

Options: `--height`, `--size-ft`, `--spacing`, `--speed`, `--side left`, `--fence`,
`--disarm-wait` (`-1`: never force-disarm). Switch out of OFFBOARD in QGC/RC to take over;
Ctrl-C lands where it is.

## Try it without drones

```bash
ros2 launch opossum_rviz sim.launch.py
# or the pieces, with a drifting child and PX4's auto-disarm off (the e-stop fires):
ros2 run opossum_gcs sim_node --ros-args -p parent_mavros:=/mavros \
  -p child_drift:="[0.9, -0.6]" -p parent_auto_disarm:=false
ros2 run opossum_gcs coordinator --ros-args \
  --params-file $(ros2 pkg prefix opossum_gcs)/share/opossum_gcs/config/gcs.yaml -p parent_mavros:=/mavros
ros2 action send_goal /coordinator/mission opossum_interfaces/action/Mission "{child_id: 1}" --feedback
```

The sim's child rides on the parent, launches off it, reads its height like the distance
sensor, sees the platform tags when over it, and its reported position drifts by `child_drift`;
`parent_auto_disarm: false` exercises the e-stop.
