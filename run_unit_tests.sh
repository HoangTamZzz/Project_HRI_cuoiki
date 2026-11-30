#!/usr/bin/env bash
# Chạy Unit Tests kiểm tra tính toàn vẹn hệ thống
set -e

WORKSPACE_DIR="/home/hoangtam/ros2_ws"
source /opt/ros/humble/setup.bash
source "${WORKSPACE_DIR}/install/setup.bash"

echo "=========================================================="
echo " Chạy Unit Tests cho ur_teleop_vision"
echo "=========================================================="

python3 -m pytest "${WORKSPACE_DIR}/src/Project_cuoiki/ur_teleop_vision/test" -v
