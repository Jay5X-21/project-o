ros2 run lab6_capture capture_images --ros-args -p image_topic:=/IMAGE_TOPIC

python3 calibrate.py ../captures/calib_<date>_<time> --cols 7 --rows 6 --square 0.025