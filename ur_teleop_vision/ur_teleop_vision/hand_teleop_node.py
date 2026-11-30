#!/usr/bin/env python3
"""
Hand Teleoperation Vision Node for UR3 / UR3e.

Captures RGB video stream from camera, extracts 21 hand landmarks using MediaPipe
(supporting both classic solutions and modern MediaPipe Tasks API),
applies EMA smoothing, detects pinch gesture via Schmitt Trigger, and publishes
Cartesian twist velocity commands to MoveIt Servo and gripper commands to the gripper relay.

Ref: Báo cáo Kỹ thuật: Hệ thống Điều khiển Gắp đặt Từ xa Thời gian thực trên UR3 qua Thị giác Bàn tay
"""

import os
import sys
import time
import urllib.request
from typing import Optional, List, Tuple

import cv2
import numpy as np
import mediapipe as mp

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool

from ament_index_python.packages import get_package_share_directory

from ur_teleop_vision.signal_processing import EMAFilter, PinchDetector, WorkspaceMapper


class _HTTPMJPEGCapture:
    """Minimal HTTP MJPEG stream reader compatible with cv2.VideoCapture interface."""

    def __init__(self, url: str, timeout: float = 5.0):
        self._stream = urllib.request.urlopen(url, timeout=timeout)
        self._buf = bytearray()
        self._opened = True

    def isOpened(self) -> bool:
        return self._opened

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        if not self._opened:
            return False, None
        try:
            while True:
                chunk = self._stream.read(8192)
                if not chunk:
                    self._opened = False
                    return False, None
                self._buf.extend(chunk)
                start = self._buf.find(b'\xff\xd8')
                end = self._buf.find(b'\xff\xd9', start + 2) if start != -1 else -1
                if start != -1 and end != -1:
                    jpg = bytes(self._buf[start:end + 2])
                    del self._buf[:end + 2]
                    frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                    if frame is not None:
                        return True, frame
        except Exception:
            self._opened = False
            return False, None

    def release(self) -> None:
        self._opened = False
        try:
            self._stream.close()
        except Exception:
            pass


class HandTeleopNode(Node):
    """ROS 2 Node for camera-based hand teleoperation of UR3."""

    def __init__(self):
        super().__init__('hand_teleop_node')

        # Declare ROS 2 Parameters
        self.declare_parameter('camera_id', 0)
        self.declare_parameter('frame_width', 640)
        self.declare_parameter('frame_height', 480)
        self.declare_parameter('alpha', 0.3)
        self.declare_parameter('close_thresh', 0.22)
        self.declare_parameter('open_thresh', 0.38)
        self.declare_parameter('deadband', 0.03)
        self.declare_parameter('max_linear_vel', 0.3)
        self.declare_parameter('max_angular_vel', 0.5)
        self.declare_parameter('gain_x', 2.0)
        self.declare_parameter('gain_y', 1.5)
        self.declare_parameter('gain_z', 1.5)
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('show_gui', True)
        self.declare_parameter('watchdog_timeout', 0.1)
        self.declare_parameter('model_path', '')

        # Retrieve parameter values
        camera_id_param = self.get_parameter('camera_id').value
        try:
            self.camera_id = int(camera_id_param)
        except (ValueError, TypeError):
            self.camera_id = str(camera_id_param)

        self.frame_width = int(self.get_parameter('frame_width').value)
        self.frame_height = int(self.get_parameter('frame_height').value)
        self.alpha = float(self.get_parameter('alpha').value)
        self.close_thresh = float(self.get_parameter('close_thresh').value)
        self.open_thresh = float(self.get_parameter('open_thresh').value)
        self.deadband = float(self.get_parameter('deadband').value)
        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_angular_vel = float(self.get_parameter('max_angular_vel').value)
        self.gain_x = float(self.get_parameter('gain_x').value)
        self.gain_y = float(self.get_parameter('gain_y').value)
        self.gain_z = float(self.get_parameter('gain_z').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.show_gui = bool(self.get_parameter('show_gui').value)
        self.watchdog_timeout = float(self.get_parameter('watchdog_timeout').value)
        self.model_path = str(self.get_parameter('model_path').value)

        # Headless detection: if DISPLAY is not set, force show_gui to False
        if self.show_gui and ('DISPLAY' not in os.environ or not os.environ['DISPLAY']):
            self.get_logger().warn("DISPLAY environment variable not set. Running in headless mode (GUI disabled).")
            self.show_gui = False

        # Publishers
        self.twist_pub = self.create_publisher(
            TwistStamped, '/servo_node/delta_twist_cmds', 10)
        self.gripper_pub = self.create_publisher(
            Bool, '/gripper_command', 10)

        # Signal Processing Modules
        self.ema_filter = EMAFilter(alpha=self.alpha)
        self.pinch_detector = PinchDetector(
            close_thresh=self.close_thresh, open_thresh=self.open_thresh)
        self.workspace_mapper = WorkspaceMapper(
            deadband=self.deadband,
            gain_x=self.gain_x,
            gain_y=self.gain_y,
            gain_z=self.gain_z,
            max_linear_vel=self.max_linear_vel,
            max_angular_vel=self.max_angular_vel
        )

        # MediaPipe Backend Initialization
        self.backend = None  # 'solutions' or 'tasks'
        self.hands_solution = None
        self.task_recognizer = None
        self._init_mediapipe()

        # Camera Initialization
        self.cap: Optional[cv2.VideoCapture] = None
        self._init_camera()

        # Teleoperation Tracking State
        self.reference_pos: Optional[np.ndarray] = None
        self.filtered_pos: Optional[np.ndarray] = None
        self.last_detection_time = time.time()
        self.is_gripped = False

        # Execution Timer (Nominal 30 Hz)
        timer_period = 1.0 / self.publish_rate if self.publish_rate > 0 else (1.0 / 30.0)
        self.timer = self.create_timer(timer_period, self.process_frame)

        self.get_logger().info(
            f"Hand Teleoperation Vision Node initialized at {self.publish_rate} Hz. "
            f"Backend: {self.backend}, Camera: {self.camera_id}, Frame: {self.frame_id}, GUI: {self.show_gui}"
        )

    def _init_mediapipe(self) -> None:
        """Initialize MediaPipe using either solutions.hands or tasks.python.vision."""
        if hasattr(mp, 'solutions') and hasattr(mp.solutions, 'hands'):
            try:
                self.mp_hands = mp.solutions.hands
                self.hands_solution = self.mp_hands.Hands(
                    static_image_mode=False,
                    max_num_hands=1,
                    min_detection_confidence=0.7,
                    min_tracking_confidence=0.6
                )
                self.mp_draw = mp.solutions.drawing_utils
                self.backend = 'solutions'
                self.get_logger().info("Using MediaPipe classic solutions backend.")
                return
            except Exception as e:
                self.get_logger().warn(f"Failed to initialize mp.solutions: {e}")

        # Fallback to MediaPipe Tasks API
        try:
            from mediapipe.tasks import python
            from mediapipe.tasks.python import vision

            candidate_paths = [
                self.model_path,
                os.path.join(os.path.dirname(__file__), '..', 'models', 'gesture_recognizer.task'),
                '/home/hoangtam/ros2_ws/src/Project_cuoiki/ur_teleop_vision/models/gesture_recognizer.task',
                '/home/hoangtam/ros2_ws/src/Turtlebot_4_cuchitay/turtlebot4_gesture_control/models/gesture_recognizer.task',
            ]
            try:
                pkg_share = get_package_share_directory('ur_teleop_vision')
                candidate_paths.append(os.path.join(pkg_share, 'models', 'gesture_recognizer.task'))
            except Exception:
                pass

            resolved_model = None
            for p in candidate_paths:
                if p and os.path.exists(p):
                    resolved_model = p
                    break

            if resolved_model is not None:
                base_options = python.BaseOptions(model_asset_path=resolved_model)
                options = vision.GestureRecognizerOptions(
                    base_options=base_options,
                    running_mode=vision.RunningMode.IMAGE,
                    num_hands=1,
                    min_hand_detection_confidence=0.7,
                    min_hand_presence_confidence=0.6,
                    min_tracking_confidence=0.6
                )
                self.task_recognizer = vision.GestureRecognizer.create_from_options(options)
                self.backend = 'tasks'
                self.get_logger().info(f"Using MediaPipe Tasks backend with model: {resolved_model}")
            else:
                self.get_logger().warn("No MediaPipe task model found. MediaPipe will run in stub/mock mode.")
                self.backend = 'stub'
        except Exception as e:
            self.get_logger().warn(f"MediaPipe Tasks initialization failed: {e}. Running in stub mode.")
            self.backend = 'stub'

    def _init_camera(self) -> None:
        """Initialize the video capture device."""
        try:
            if isinstance(self.camera_id, str) and self.camera_id.startswith(('http://', 'https://')):
                self.cap = _HTTPMJPEGCapture(self.camera_id)
            elif isinstance(self.camera_id, int):
                self.cap = cv2.VideoCapture(self.camera_id, cv2.CAP_V4L2)
            else:
                self.cap = cv2.VideoCapture(self.camera_id)
            if self.cap.isOpened():
                if isinstance(self.camera_id, int):
                    # Use MJPG to avoid YUYV bandwidth drops (green frames) over USB/IP in WSL2
                    self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                    self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                if not isinstance(self.cap, _HTTPMJPEGCapture):
                    self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.frame_width)
                    self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.frame_height)
                self.get_logger().info(f"Successfully opened video capture device {self.camera_id}")
            else:
                self.get_logger().warn(
                    f"Video device {self.camera_id} is not accessible. "
                    "Node will keep running and monitor watchdog."
                )
        except Exception as e:
            self.get_logger().error(f"Error opening camera {self.camera_id}: {str(e)}")
            self.cap = None

    def _extract_landmarks(self, rgb_frame: np.ndarray) -> Optional[List[Tuple[float, float, float]]]:
        """Extract 21 landmarks (x, y, z) from RGB frame."""
        if self.backend == 'solutions' and self.hands_solution is not None:
            results = self.hands_solution.process(rgb_frame)
            if results.multi_hand_landmarks:
                hl = results.multi_hand_landmarks[0]
                return [(lm.x, lm.y, lm.z) for lm in hl.landmark]
        elif self.backend == 'tasks' and self.task_recognizer is not None:
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)
            result = self.task_recognizer.recognize(mp_image)
            if result.hand_landmarks and len(result.hand_landmarks) > 0:
                hl = result.hand_landmarks[0]
                return [(lm.x, lm.y, lm.z) for lm in hl]
        return None

    def process_frame(self) -> None:
        """Main processing loop executed at 30 Hz."""
        current_time = time.time()

        if self.cap is None or not self.cap.isOpened():
            self._publish_stop_twist()
            return

        ret, frame = self.cap.read()
        if not ret or frame is None:
            if (current_time - self.last_detection_time) > self.watchdog_timeout:
                self._handle_no_hand()
            return

        frame = cv2.flip(frame, 1)
        rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        landmarks = self._extract_landmarks(rgb_frame)

        if landmarks is not None and len(landmarks) >= 21:
            self.last_detection_time = current_time

            wrist = np.array(landmarks[0])
            thumb = np.array(landmarks[4])
            index_tip = np.array(landmarks[8])
            mid_mcp = np.array(landmarks[9])

            # Apply EMA Filter on wrist position
            self.filtered_pos = self.ema_filter.filter(wrist)

            if self.reference_pos is None:
                self.reference_pos = self.filtered_pos.copy()

            # Compute delta relative to reference
            delta = self.filtered_pos - self.reference_pos

            # Compute Twist command
            vx, vy, vz = self.workspace_mapper.compute_twist(delta)
            self._publish_twist(vx, vy, vz)

            # Pinch detection for Gripper Control
            prev_grip = self.is_gripped
            pinch_dist, self.is_gripped = self.pinch_detector.update(
                wrist, thumb, index_tip, mid_mcp)

            # Trigger command only on state transition
            if self.is_gripped != prev_grip:
                self.publish_gripper(self.is_gripped)
                self.get_logger().info(
                    f"Gripper state -> {'CLOSED (GRASP)' if self.is_gripped else 'OPEN (RELEASE)'} "
                    f"(pinch_dist: {pinch_dist:.3f})"
                )

            # Draw landmarks and status
            if self.show_gui:
                h, w, _ = frame.shape
                # Draw landmarks
                for pt in [wrist, thumb, index_tip, mid_mcp]:
                    cx, cy = int(pt[0] * w), int(pt[1] * h)
                    cv2.circle(frame, (cx, cy), 6, (0, 255, 255), -1)
                # Line between thumb and index
                pt_thumb = (int(thumb[0] * w), int(thumb[1] * h))
                pt_index = (int(index_tip[0] * w), int(index_tip[1] * h))
                line_color = (0, 0, 255) if self.is_gripped else (0, 255, 0)
                cv2.line(frame, pt_thumb, pt_index, line_color, 2)

                status_text = (
                    f"Pinch: {pinch_dist:.2f} | "
                    f"Grip: {'ON' if self.is_gripped else 'OFF'} | "
                    f"Vx:{vx:+.2f} Vy:{vy:+.2f} Vz:{vz:+.2f}"
                )
                cv2.putText(frame, status_text, (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, line_color, 2)
        else:
            if (current_time - self.last_detection_time) > self.watchdog_timeout:
                self._handle_no_hand()

        if self.show_gui:
            try:
                cv2.imshow("Hand Teleop View", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord('r'):
                    self.reference_pos = None
                    self.get_logger().info("Reference origin reset by user.")
                elif key == 27:
                    rclpy.shutdown()
            except Exception as e:
                self.get_logger().warn(f"cv2.imshow failed ({e}), disabling GUI.")
                self.show_gui = False

    def _handle_no_hand(self) -> None:
        """Handle case when no hand is present (Watchdog Safety)."""
        self.filtered_pos = None
        self.reference_pos = None
        self.ema_filter.reset()
        self._publish_stop_twist()

    def _publish_twist(self, vx: float, vy: float, vz: float) -> None:
        """Publish Cartesian TwistStamped message to MoveIt Servo."""
        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.header.frame_id = self.frame_id

        twist_msg.twist.linear.x = vx
        twist_msg.twist.linear.y = vy
        twist_msg.twist.linear.z = vz
        twist_msg.twist.angular.x = 0.0
        twist_msg.twist.angular.y = 0.0
        twist_msg.twist.angular.z = 0.0

        self.twist_pub.publish(twist_msg)

    def _publish_stop_twist(self) -> None:
        """Publish zero-velocity TwistStamped message to halt robot motion."""
        stop_twist = TwistStamped()
        stop_twist.header.stamp = self.get_clock().now().to_msg()
        stop_twist.header.frame_id = self.frame_id
        self.twist_pub.publish(stop_twist)

    def publish_gripper(self, close: bool) -> None:
        """Publish gripper open/close boolean command."""
        msg = Bool()
        msg.data = close
        self.gripper_pub.publish(msg)

    def destroy_node(self):
        """Cleanup hardware resources upon node destruction."""
        self._publish_stop_twist()
        if self.cap is not None and self.cap.isOpened():
            self.cap.release()
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HandTeleopNode()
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
