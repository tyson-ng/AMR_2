#!/bin/bash
WS_PATH="/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws"

# Dọn dẹp triệt để các tiến trình cũ tránh xung đột /cmd_vel, /tf hoặc RViz2 treo
pkill -f "teleop_arrows.py" 2>/dev/null || true
pkill -f "micro_ros_agent" 2>/dev/null || true
pkill -f "slam_toolbox" 2>/dev/null || true
pkill -f "kaiaai" 2>/dev/null || true
pkill -f "rviz2" 2>/dev/null || true
sleep 0.5

# Tự động đóng cửa sổ điều khiển khi tắt script chính bằng Ctrl+C
trap 'pkill -f "teleop_arrows.py" 2>/dev/null || true' EXIT

# Khởi chạy cửa sổ điều khiển bắt sự kiện nhả phím tức thì
source /opt/ros/jazzy/setup.bash
source $WS_PATH/install/setup.bash
python3 $WS_PATH/scripts/teleop_arrows.py &

# Khởi chạy toàn bộ hệ sinh thái SLAM + RViz2
cd "/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws/maps"
ros2 launch $WS_PATH/launch/slam_system.launch.py
