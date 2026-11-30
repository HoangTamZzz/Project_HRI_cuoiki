#!/usr/bin/env bash
# Script 1: Khởi chạy mô phỏng Gazebo Fortress + RViz + MoveIt Servo
set -e

WORKSPACE_DIR="/home/hoangtam/ros2_ws"
source /opt/ros/humble/setup.bash
source "${WORKSPACE_DIR}/install/setup.bash"

echo "=========================================================="
echo " [1/3] Khởi chạy Mô phỏng Gazebo Fortress & MoveIt 2 (UR3e)"
echo "=========================================================="

ros2 launch ur_teleop_vision sim_teleop.launch.py ur_type:=ur3e gazebo_gui:=true launch_rviz:=true launch_servo:=false launch_vision:=false
