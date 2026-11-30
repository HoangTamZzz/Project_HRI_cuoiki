"""Unit tests for ROS 2 Node initialization and interfaces."""

import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool

from ur_teleop_vision.hand_teleop_node import HandTeleopNode
from ur_teleop_vision.gripper_relay_node import GripperRelayNode


@pytest.fixture(scope="module")
def rclpy_init():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_hand_teleop_node_instantiation(rclpy_init):
    # Pass headless configuration and dummy camera index
    node = HandTeleopNode()
    assert node.get_name() == 'hand_teleop_node'
    assert node.alpha == 0.3
    assert node.close_thresh == 0.22
    assert node.open_thresh == 0.38
    assert node.frame_id == 'base_link'

    # Verify topics
    pubs = [pub.topic_name for pub in node.publishers]
    assert '/servo_node/delta_twist_cmds' in pubs
    assert '/gripper_command' in pubs

    node.destroy_node()


def test_gripper_relay_node_instantiation(rclpy_init):
    node = GripperRelayNode()
    assert node.get_name() == 'gripper_relay_node'
    assert node.closed_pos == 0.8
    assert node.opened_pos == 0.0

    subs = [sub.topic_name for sub in node.subscriptions]
    assert '/gripper_command' in subs

    node.destroy_node()
