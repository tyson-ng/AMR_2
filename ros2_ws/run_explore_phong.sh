#!/usr/bin/env bash
set -e
WS_DIR="$HOME/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws"

for pat in "[m]icro_ros_agent" "[s]lam_toolbox" "[k]aiaai" "[r]viz2" "[c]ontroller_server" "[p]lanner_server" "[b]t_navigator" "[b]ehavior_server" "[v]elocity_smoother" "[s]moother_server" "[w]aypoint_follower" "[c]ollision_monitor" "[d]ocking_server" "[l]ifecycle_manager" "[e]xplore_node" "[s]can_filter" "[r]obot_state_publisher"; do
  pkill -9 -f "$pat" 2>/dev/null || true
done
sleep 0.5

source /opt/ros/jazzy/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
fi

echo "[AUTO EXPLORE - PHONG] Dang khoi dong he thong tu dong kham pha..."
cd "/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws/maps"
exec ros2 launch "$WS_DIR/launch/explore_phong.launch.py"
