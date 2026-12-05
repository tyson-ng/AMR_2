#!/usr/bin/env bash
set -e

MODE="${1:-saban}"
WS_DIR="$HOME/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws"
LAUNCH_PID=""

if [[ "$MODE" != "saban" && "$MODE" != "phong" ]]; then
  echo "Cach dung: ./run_mission_gui.sh [saban|phong]"
  exit 1
fi

if [ "$MODE" == "saban" ]; then
  LAUNCH_FILE="$WS_DIR/launch/nav2_system.launch.py"
  MAP_FILE="$WS_DIR/maps/map_saban.yaml"
else
  LAUNCH_FILE="$WS_DIR/launch/nav2_phong.launch.py"
  MAP_FILE="$WS_DIR/maps/map_phong.yaml"
fi

if [ ! -f "$MAP_FILE" ]; then
  echo "[LOI] Khong tim thay file ban do: $MAP_FILE"
  exit 1
fi

kill_ros_procs() {
  for pat in \
    "[m]icro_ros_agent" "[s]lam_toolbox" "[k]aiaai" "[r]viz2" \
    "[c]ontroller_server" "[p]lanner_server" "[b]t_navigator" \
    "[b]ehavior_server" "[v]elocity_smoother" "[s]moother_server" \
    "[w]aypoint_follower" "[c]ollision_monitor" "[d]ocking_server" \
    "[o]pennav_docking" "[l]ifecycle_manager" "[e]xplore_node" \
    "[s]can_filter" "[r]obot_state_publisher" "[m]ap_server" \
    "[a]mcl" "[r]oute_server" "[c]ostmap_filter" \
    "[s]tatic_transform_publisher" "[t]elem" "[t]eleop_arrows"; do
    pkill -9 -f "$pat" 2>/dev/null || true
  done
}

kill_ros_procs
sleep 0.6

source /opt/ros/jazzy/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
fi

cleanup() {
  echo ""
  echo "[DANG DUNG HE THONG] Tat toan bo Nav2 va micro_ros_agent..."
  kill $LAUNCH_PID 2>/dev/null || true
  kill_ros_procs
}
trap cleanup EXIT INT TERM

echo "[1/2] Khoi dong micro_ros_agent & Nav2 nen (Che do: $MODE)..."
: > /tmp/nav2_mission.log
ros2 launch "$LAUNCH_FILE" headless:=true >/tmp/nav2_mission.log 2>&1 &
LAUNCH_PID=$!
sleep 3.5

if ! kill -0 $LAUNCH_PID 2>/dev/null; then
  echo "[LOI KHOI DONG NAV2] Chi tiet loi:"
  cat /tmp/nav2_mission.log
  exit 1
fi

echo "[2/2] Mo giao dien dieu phoi nhiem vu! (Hay bat nguon xe hoac bam RST tren ESP32 sau khi cua so hien len)"
python3 "$WS_DIR/scripts/mission_gui.py" --mode "$MODE"
