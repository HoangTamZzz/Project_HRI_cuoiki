"""Physical Hardware Deployment Launch for UR3 / UR3e Robot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ur_type_arg = DeclareLaunchArgument(
        'ur_type',
        default_value='ur3e',
        choices=['ur3', 'ur3e'],
        description='Type of UR robot'
    )
    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        default_value='192.168.1.10',
        description='Static IP address of the UR Control Box'
    )
    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='true',
        description='Launch RViz for visualization'
    )
    camera_id_arg = DeclareLaunchArgument(
        'camera_id',
        default_value='0',
        description='Camera index'
    )

    ur_type = LaunchConfiguration('ur_type')
    robot_ip = LaunchConfiguration('robot_ip')
    launch_rviz = LaunchConfiguration('launch_rviz')
    camera_id = LaunchConfiguration('camera_id')

    # Official Universal Robots ROS 2 Driver
    ur_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ur_robot_driver'),
                'launch',
                'ur_control.launch.py'
            ])
        ),
        launch_arguments={
            'ur_type': ur_type,
            'robot_ip': robot_ip,
            'launch_rviz': launch_rviz,
        }.items(),
    )

    # MoveIt Servo Node for Real Robot
    servo_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ur_teleop_vision'),
                'launch',
                'servo.launch.py'
            ])
        ),
        launch_arguments={
            'ur_type': ur_type,
            'use_sim_time': 'false',
            'description_package': 'ur_description',
            'description_file': 'ur.urdf.xacro',
            'moveit_config_package': 'ur_moveit_config',
            'moveit_config_file': 'ur.srdf.xacro',
        }.items(),
    )

    # Vision Teleoperation and Gripper Relay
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
            'use_sim_time': 'false',
        }.items(),
    )

    return LaunchDescription([
        ur_type_arg,
        robot_ip_arg,
        launch_rviz_arg,
        camera_id_arg,
        ur_driver,
        servo_node,
        vision_teleop,
    ])
