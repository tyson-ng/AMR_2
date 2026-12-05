#!/usr/bin/env bash
set -e
WS_DIR="$HOME/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws"

pkill -9 -f "[r]osbridge_websocket" 2>/dev/null || true
pkill -9 -f "[w]eb_telemetry_bridge.py" 2>/dev/null || true
sleep 0.3

source /opt/ros/jazzy/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
fi

LAN_IP=$(hostname -I | awk '{print $1}')
echo "=========================================================="
echo "[WEB REMOTE] Dang mo cong dieu khien qua dien thoai:"
echo "  -> Mo trinh duyet dien thoai truy cap: http://${LAN_IP}:8080"
echo "  -> WebSocket rosbridge_server:       ws://${LAN_IP}:9090"
echo "=========================================================="

ros2 run rosbridge_server rosbridge_websocket --ros-args -p port:=9090 &
BRIDGE_PID=$!
trap "kill -INT $BRIDGE_PID 2>/dev/null || true" EXIT INT TERM

exec python3 "$WS_DIR/scripts/web_telemetry_bridge.py"
