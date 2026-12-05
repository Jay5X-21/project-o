#!/usr/bin/env bash
# Start the micro-ROS agent the drone ESP32s connect to over Wi-Fi (UDP):
# sources ROS and the micro-ROS workspace, then runs the agent.
#
#   ros_workspace/tools/micro_ros_agent.sh          # UDP port 8888
#   ros_workspace/tools/micro_ros_agent.sh 9999     # another port
#
# If the micro-ROS workspace isn't ~/microros_ws, change MICROROS_WS below
# or run:  MICROROS_WS=/path/to/ws ros_workspace/tools/micro_ros_agent.sh

MICROROS_WS="${MICROROS_WS:-$HOME/microros_ws}"
PORT="${1:-8888}"
DISTRO="${ROS_DISTRO:-humble}"

if [ ! -f "$MICROROS_WS/install/local_setup.bash" ]; then
    echo "No built micro-ROS workspace at $MICROROS_WS" >&2
    echo "Set MICROROS_WS to the folder you normally cd into to run the agent." >&2
    exit 1
fi

source "/opt/ros/$DISTRO/setup.bash"
cd "$MICROROS_WS" || exit 1
source install/local_setup.bash

# The firmware's agent IP (menuconfig: micro-ROS Settings -> micro-ROS Agent IP)
# has to be one of this machine's addresses.
echo "This machine's IPv4 addresses:"
ip -4 -o addr show scope global | awk '{print "  " $2 "  " $4}'
echo "Starting micro-ROS agent on UDP port $PORT (Ctrl-C to stop)"

exec ros2 run micro_ros_agent micro_ros_agent udp4 --port "$PORT"
