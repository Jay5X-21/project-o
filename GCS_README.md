ros2 launch opossum_gcs gcs.launch.py, then publish to /gcs/mission/start. 

cd ~/microros_ws
source install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

ros2 launch opossum_gcs vision.launch.py