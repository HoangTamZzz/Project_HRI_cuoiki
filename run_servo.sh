#!/usr/bin/env bash
# Script 2: Khởi chạy MoveIt Servo Node độc lập với ur_servo_config.yaml
set -e

WORKSPACE_DIR="/home/hoangtam/ros2_ws"
source /opt/ros/humble/setup.bash
source "${WORKSPACE_DIR}/install/setup.bash"

echo "=========================================================="
echo " [2/3] Kích hoạt MoveIt Servo Node (UR3e, 50 Hz)"
echo "=========================================================="

ros2 launch ur_teleop_vision servo.launch.py ur_type:=ur3e use_sim_time:=true
