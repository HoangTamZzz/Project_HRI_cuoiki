#!/usr/bin/env python3
"""
Gripper Relay Node for UR3 / Robotiq 2F-85 Gripper.

Receives high-level Boolean grasp/release commands on `/gripper_command`
and invokes ROS 2 Action servers (`control_msgs/action/GripperCommand` or
`control_msgs/action/FollowJointTrajectory`) to actuate the Robotiq 2F-85 gripper
in Gazebo Fortress simulation or on the physical robot.

Ref: Báo cáo Kỹ thuật: Hệ thống Điều khiển Gắp đặt Từ xa Thời gian thực trên UR3 qua Thị giác Bàn tay
"""

import time
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Bool
from control_msgs.action import GripperCommand, FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


class GripperRelayNode(Node):
    """Relays boolean gripper requests to ros2_control Gripper / Joint Trajectory action servers."""

    def __init__(self):
        super().__init__('gripper_relay_node')

        # Parameters
        self.declare_parameter('gripper_action_name', '/robotiq_gripper_controller/gripper_cmd')
        self.declare_parameter('gripper_action_type', 'gripper_command')  # 'gripper_command' or 'follow_joint_trajectory'
        self.declare_parameter('joint_name', 'robotiq_85_left_knuckle_joint')
        self.declare_parameter('closed_position', 0.8)
        self.declare_parameter('opened_position', 0.0)
        self.declare_parameter('max_effort', 50.0)
        self.declare_parameter('trajectory_duration', 0.5)

        self.action_name = self.get_parameter('gripper_action_name').value
        self.action_type = self.get_parameter('gripper_action_type').value.lower()
        self.joint_name = self.get_parameter('joint_name').value
        self.closed_pos = float(self.get_parameter('closed_position').value)
        self.opened_pos = float(self.get_parameter('opened_position').value)
        self.max_effort = float(self.get_parameter('max_effort').value)
        self.traj_duration = float(self.get_parameter('trajectory_duration').value)

        # Action clients
        self.gripper_client: Optional[ActionClient] = None
        self.trajectory_client: Optional[ActionClient] = None

        if self.action_type == 'follow_joint_trajectory':
            self.trajectory_client = ActionClient(self, FollowJointTrajectory, self.action_name)
            self.get_logger().info(f"Initialized FollowJointTrajectory action client on: {self.action_name}")
        else:
            self.gripper_client = ActionClient(self, GripperCommand, self.action_name)
            self.get_logger().info(f"Initialized GripperCommand action client on: {self.action_name}")

        # Current state
        self.is_gripped = False

        # Subscription to /gripper_command
        self.sub_gripper = self.create_subscription(
            Bool,
            '/gripper_command',
            self.gripper_callback,
            10
        )

        self.get_logger().info("Gripper Relay Node is running. Listening on /gripper_command...")

    def gripper_callback(self, msg: Bool) -> None:
        """Handle incoming boolean grasp (True) / release (False) command."""
        target_state = msg.data
        if target_state == self.is_gripped:
            return

        self.is_gripped = target_state
        action_verb = "CLOSE (GRASP)" if self.is_gripped else "OPEN (RELEASE)"
        self.get_logger().info(f"Received gripper command: {action_verb}")

        target_pos = self.closed_pos if self.is_gripped else self.opened_pos

        if self.action_type == 'follow_joint_trajectory' and self.trajectory_client is not None:
            self._send_trajectory_goal(target_pos)
        elif self.gripper_client is not None:
            self._send_gripper_goal(target_pos)

    def _send_gripper_goal(self, target_position: float) -> None:
        """Send goal to GripperCommand action server."""
        if not self.gripper_client.server_is_ready():
            self.get_logger().warn(
                f"Action server '{self.action_name}' is not ready yet. Skipping goal."
            )
            return

        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = target_position
        goal_msg.command.max_effort = self.max_effort

        send_future = self.gripper_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._goal_response_callback)

    def _send_trajectory_goal(self, target_position: float) -> None:
        """Send goal to FollowJointTrajectory action server."""
        if not self.trajectory_client.server_is_ready():
            self.get_logger().warn(
                f"Action server '{self.action_name}' is not ready yet. Skipping goal."
            )
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = [self.joint_name]

        point = JointTrajectoryPoint()
        point.positions = [target_position]
        point.velocities = [0.0]
        point.time_from_start = Duration(seconds=self.traj_duration).to_msg()
        goal_msg.trajectory.points.append(point)

        send_future = self.trajectory_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("Gripper command goal was rejected by action server.")
            return

        self.get_logger().info("Gripper command goal accepted by controller.")
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(self._get_result_callback)

    def _get_result_callback(self, future) -> None:
        result = future.result().result
        self.get_logger().info("Gripper movement execution finished.")


def main(args=None):
    rclpy.init(args=args)
    node = GripperRelayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
