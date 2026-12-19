## Every flight

### Parent (Jetson), in tmux

```bash
# Camera: infrared on, IR emitter off (the SLAM tracks the ground, not the dots), IMU on
tmux new -s cam
ros2 launch realsense2_camera rs_launch.py \
  enable_color:=false enable_depth:=false enable_infra1:=true enable_infra2:=true \
  depth_module.infra_profile:=640x480x30 depth_module.emitter_enabled:=0 \
  enable_gyro:=true enable_accel:=true accel_fps:=250 gyro_fps:=200 unite_imu_method:=2

tmux new -s mavros
ros2 run mavros mavros_node --ros-args \
  -p fcu_url:=/dev/ttyTHS1:115200 -p gcs_url:=udp://@10.42.10.218:14550

ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 32, message_rate: 30.0}"
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 31, message_rate: 50.0}"
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 245, message_rate: 5.0}"

tmux new -d -s slam 'ros2 launch parent_slam parent_slam.launch.py'

tmux new -s coord
ros2 launch opossum_gcs coordinator.launch.py
```

```bash
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 32, message_rate: 30.0}"
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 31, message_rate: 50.0}"
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 245, message_rate: 5.0}"

tmux send-keys -t slam C-c    
tmux new -d -s slam 'ros2 launch parent_slam parent_slam.launch.py'
```

```bash
tmux send-keys -t coord C-c; tmux send-keys -t slam C-c; tmux send-keys -t cam C-c; tmux send-keys -t mavros C-c
sync
```

```bash
ros2 run parent_slam grid_flight --height 5.0 --size-ft 20 --spacing 2.0 --speed 0.5 --side left
```

### Child host

```bash
cd ~/microros_ws && source install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

ros2 launch opossum_gcs vision.launch.py

### Fly

```bash
ros2 action send_goal /coordinator/mission opossum_interfaces/action/Mission "{child_id: 1}" --feedback
```

```bash
`ros2 topic pub --once /gcs/drone_1/command std_msgs/msg/String "{data: COMMAND_KILL}"`.
```

### After

```bash
rsync -av op@10.42.10.1:opossum_logs/ ~/opossum_logs/parent/
rsync -av op@10.42.10.1:opossum_mosaics/ ~/opossum_mosaics/parent/
rsync -av <child host>:opossum_logs/drone_1/ ~/opossum_logs/drone_1/
rsync -av <child host>:opossum_mosaics/drone_1/ ~/opossum_mosaics/drone_1/
```

## Parent alone

3 m, 30 x 30 ft to the right of the nose

```bash
ros2 run parent_slam grid_flight             
```
