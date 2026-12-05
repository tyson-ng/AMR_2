#!/usr/bin/env bash
set -e

WS_DIR="$HOME/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws"
GRAPH_FILE="$WS_DIR/maps/map_phong_graph.posegraph"

if [ ! -f "$GRAPH_FILE" ]; then
  echo "[CHUA CO BAN DO DO THI] Khong tim thay: $GRAPH_FILE"
  echo "Hay chay ./run_slam_phong.sh, quet phong roi bam 'Serialize Map' voi ten: maps/map_phong_graph"
  exit 1
fi

source /opt/ros/jazzy/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
fi

cleanup() {
  echo ""
  echo "[DANG DUNG HE THONG] Tat Nav2 Localization va micro_ros_agent..."
  kill $LAUNCH_PID $AGENT_PID 2>/dev/null || true
  wait $LAUNCH_PID $AGENT_PID 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[1/2] Khoi dong micro_ros_agent (UDP 8888)..."
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 &
AGENT_PID=$!
sleep 1.5

echo "[2/2] Khoi dong Nav2 voi slam_toolbox Localization Mode..."
ros2 launch "$WS_DIR/launch/nav2_phong_loc.launch.py" &
LAUNCH_PID=$!
wait $LAUNCH_PID
