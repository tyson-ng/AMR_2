#!/bin/bash
WS_PATH="/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws"

# Dọn dẹp triệt để các tiến trình SLAM và Nav2 cũ tránh xung đột TF
pkill -f "teleop_arrows.py" 2>/dev/null || true
pkill -f "micro_ros_agent" 2>/dev/null || true
pkill -f "slam_toolbox" 2>/dev/null || true
pkill -f "nav2" 2>/dev/null || true
pkill -f "amcl" 2>/dev/null || true
pkill -f "map_server" 2>/dev/null || true
pkill -f "kaiaai" 2>/dev/null || true
pkill -f "rviz2" 2>/dev/null || true
sleep 0.5

# Tự động đóng cửa sổ điều khiển tay khi tắt script chính bằng Ctrl+C
trap 'pkill -f "teleop_arrows.py" 2>/dev/null || true' EXIT

source /opt/ros/jazzy/setup.bash
source $WS_PATH/install/setup.bash

# Mở bảng điều khiển tay dự phòng (nhích xe khi định vị AMCL hoặc phanh Space)
python3 $WS_PATH/scripts/teleop_arrows.py &

# Khởi chạy hệ thống định vị AMCL + điều hướng tự hành Nav2 cho phòng thật
ros2 launch $WS_PATH/launch/nav2_phong.launch.py
