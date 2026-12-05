#!/usr/bin/env bash
set -e
WS_DIR="$HOME/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws"
source /opt/ros/jazzy/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
fi
python3 "$WS_DIR/scripts/amr_control_center.py"
