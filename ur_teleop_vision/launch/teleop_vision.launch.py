"""Launch Hand Teleoperation Vision Node and Gripper Relay Node."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('ur_teleop_vision')
    default_params_file = os.path.join(pkg_share, 'config', 'teleop_params.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Path to the ROS 2 parameters YAML file for teleoperation'
    )

    camera_id_arg = DeclareLaunchArgument(
        'camera_id',
        default_value='0',
        description='Camera index (e.g. 0) or video file / device path'
    )

    show_gui_arg = DeclareLaunchArgument(
        'show_gui',
        default_value='true',
        description='Display OpenCV camera preview window with hand skeleton'
    )

    gripper_action_arg = DeclareLaunchArgument(
        'gripper_action_name',
        default_value='/robotiq_gripper_controller/gripper_cmd',
        description='Action name of the gripper controller'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time (set true for Gazebo simulation)'
    )

    params_file = LaunchConfiguration('params_file')
    camera_id = LaunchConfiguration('camera_id')
    show_gui = LaunchConfiguration('show_gui')
    gripper_action_name = LaunchConfiguration('gripper_action_name')
    use_sim_time = LaunchConfiguration('use_sim_time')

    hand_teleop_node = Node(
        package='ur_teleop_vision',
        executable='hand_teleop_node',
        name='hand_teleop_node',
        output='screen',
        parameters=[
            params_file,
            {
                'camera_id': camera_id,
                'show_gui': show_gui,
                'use_sim_time': use_sim_time,
            }
        ]
    )

    gripper_relay_node = Node(
        package='ur_teleop_vision',
        executable='gripper_relay_node',
        name='gripper_relay_node',
        output='screen',
        parameters=[
            params_file,
            {
                'gripper_action_name': gripper_action_name,
                'use_sim_time': use_sim_time,
            }
        ]
    )

    return LaunchDescription([
        params_file_arg,
        camera_id_arg,
        show_gui_arg,
        gripper_action_arg,
        use_sim_time_arg,
        hand_teleop_node,
        gripper_relay_node,
    ])
