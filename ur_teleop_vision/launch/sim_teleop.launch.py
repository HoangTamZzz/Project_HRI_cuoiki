"""Full Simulation Launch: Gazebo Fortress + RViz + MoveIt Servo + Vision Teleoperation."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ur_type_arg = DeclareLaunchArgument(
        'ur_type',
        default_value='ur3e',
        choices=['ur3', 'ur3e'],
        description='Robot model type'
    )
    gazebo_gui_arg = DeclareLaunchArgument(
        'gazebo_gui',
        default_value='true',
        description='Launch Gazebo GUI'
    )
    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='true',
        description='Launch RViz2'
    )
    launch_vision_arg = DeclareLaunchArgument(
        'launch_vision',
        default_value='true',
        description='Launch hand teleop vision node and gripper relay'
    )
    launch_servo_arg = DeclareLaunchArgument(
        'launch_servo',
        default_value='true',
        description='Launch custom MoveIt Servo node (set false if running run_servo.sh separately)'
    )
    camera_id_arg = DeclareLaunchArgument(
        'camera_id',
        default_value='0',
        description='Camera device index or path'
    )

    ur_type = LaunchConfiguration('ur_type')
    gazebo_gui = LaunchConfiguration('gazebo_gui')
    launch_rviz = LaunchConfiguration('launch_rviz')
    launch_vision = LaunchConfiguration('launch_vision')
    launch_servo = LaunchConfiguration('launch_servo')
    camera_id = LaunchConfiguration('camera_id')

    # Simulation & MoveIt with Robotiq Gripper Workcell
    # Disable ur_moveit_config's built-in servo (which targets /forward_position_controller/commands)
    # and use our ur_teleop_vision/launch/servo.launch.py with ur_servo_config.yaml instead.
    sim_moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ur_simulation_gz'),
                'launch',
                'ur_sim_moveit.launch.py'
            ])
        ),
        launch_arguments={
            'ur_type': ur_type,
            'gazebo_gui': gazebo_gui,
            'launch_rviz': launch_rviz,
            'launch_servo': 'false',
            'runtime_config_package': 'ur3_workcell_description',
            'controllers_file': 'ur_controllers.yaml',
            'description_package': 'ur3_workcell_description',
            'description_file': 'ur3e_robotiq.urdf.xacro',
            'moveit_config_package': 'ur3_workcell_description',
            'moveit_config_file': 'ur_robotiq.srdf.xacro',
        }.items(),
    )

    # Custom MoveIt Servo Node configured for /joint_trajectory_controller/joint_trajectory
    custom_servo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ur_teleop_vision'),
                'launch',
                'servo.launch.py'
            ])
        ),
        launch_arguments={
            'ur_type': ur_type,
            'use_sim_time': 'true',
        }.items(),
        condition=IfCondition(launch_servo),
    )

    # Spawn Robotiq Gripper Controller
    gripper_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='spawner_robotiq_gripper_controller',
        output='screen',
        arguments=[
            'robotiq_gripper_controller',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '120',
        ],
    )

    # Vision Teleoperation Node & Gripper Relay
    vision_teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ur_teleop_vision'),
                'launch',
                'teleop_vision.launch.py'
            ])
        ),
        launch_arguments={
            'camera_id': camera_id,
            'gripper_action_name': '/robotiq_gripper_controller/gripper_cmd',
            'use_sim_time': 'true',
        }.items(),
        condition=IfCondition(launch_vision),
    )

    # Move UR3e from straight-up singularity (elbow=0) to a ready teleop pose after controllers spawn
    ready_pose_action = TimerAction(
        period=10.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'action', 'send_goal',
                    '/joint_trajectory_controller/follow_joint_trajectory',
                    'control_msgs/action/FollowJointTrajectory',
                    '{trajectory: {joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint], points: [{positions: [0.0, -1.57, 1.2, -1.2, -1.57, 0.0], time_from_start: {sec: 2, nanosec: 0}}]}}'
                ],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        ur_type_arg,
        gazebo_gui_arg,
        launch_rviz_arg,
        launch_vision_arg,
        launch_servo_arg,
        camera_id_arg,
        sim_moveit,
        custom_servo,
        gripper_spawner,
        ready_pose_action,
        vision_teleop,
    ])
