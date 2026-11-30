#!/usr/bin/env bash
# Script 3: Khởi chạy Giao thức Thị giác Bàn tay (MediaPipe + Gripper Relay)
set -e

WORKSPACE_DIR="/home/hoangtam/ros2_ws"
source /opt/ros/humble/setup.bash
source "${WORKSPACE_DIR}/install/setup.bash"

echo "=========================================================="
echo " [3/3] Khởi động Node Thị giác Bàn tay & Gripper Relay"
echo "=========================================================="

ros2 launch ur_teleop_vision teleop_vision.launch.py camera_id:=0 show_gui:=true use_sim_time:=true
