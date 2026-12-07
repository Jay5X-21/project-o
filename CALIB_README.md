# Camera calibration

Capture images (from `ros_workspace/` after `colcon build && source install/setup.bash`):

```bash
ros2 run lab6_capture capture_images --ros-args -p image_topic:=/IMAGE_TOPIC \
    -p output_dir:=$PWD/tools/calibration/captures
```

Calibrate (from `ros_workspace/tools/calibration/`):

```bash
python3 calibration.py captures/calib_20261204_210800 --cols 7 --rows 6 --square 0.025
```

This writes `tools/calibration/calibration/calibration.json`. To use it for a drone's
camera, point that drone's `calibration_file` in `ros_workspace/src/opossum_gcs/config/gcs.yaml`
at it. The calibration must be done at the same resolution the drone streams.


ros2 run opossum_gcs vision_node --ros-args -r __node:=child_vision \
  --params-file install/opossum_gcs/share/opossum_gcs/config/gcs.yaml \
  -p drone:=drone_1 -p image_topic:=/drone_1/camera/image_raw/compressed