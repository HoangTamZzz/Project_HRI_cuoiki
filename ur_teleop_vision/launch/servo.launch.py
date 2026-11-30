"""Launch MoveIt Servo Node for UR3 / UR3e with custom ur_servo_config.yaml."""

import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def load_yaml(package_name, file_path):
    pkg_share = get_package_share_directory(package_name)
    abs_path = os.path.join(pkg_share, file_path)
    with open(abs_path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def launch_setup(context, *args, **kwargs):
    ur_type = LaunchConfiguration("ur_type").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == 'true'

    description_package = LaunchConfiguration("description_package").perform(context)
    description_file = LaunchConfiguration("description_file").perform(context)
    moveit_config_package = LaunchConfiguration("moveit_config_package").perform(context)
    moveit_config_file = LaunchConfiguration("moveit_config_file").perform(context)

    # Robot Description
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution([FindPackageShare(description_package), "urdf", description_file]),
        " ",
        f"ur_type:={ur_type}",
        " ",
        "name:=ur",
    ])
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # Semantic Description (SRDF)
    robot_description_semantic_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution([FindPackageShare(moveit_config_package), "srdf", moveit_config_file]),
        " ",
        f"name:=ur",
        " ",
        f"ur_type:={ur_type}",
    ])
    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(robot_description_semantic_content, value_type=str)
    }

    # Load custom servo configuration
    teleop_pkg_share = get_package_share_directory("ur_teleop_vision")
    servo_yaml_path = os.path.join(teleop_pkg_share, "config", "ur_servo_config.yaml")
    with open(servo_yaml_path, 'r', encoding='utf-8') as f:
        servo_yaml = yaml.safe_load(f)

    servo_params = {"moveit_servo": servo_yaml}

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node_main",
        name="servo_node",
        output="screen",
        parameters=[
            servo_params,
            robot_description,
            robot_description_semantic,
            {"use_sim_time": use_sim_time},
        ],
    )

    # Automatically activate MoveIt Servo after node startup
    start_servo_call = TimerAction(
        period=3.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "service", "call",
                    "/servo_node/start_servo",
                    "std_srvs/srv/Trigger",
                    "{}"
                ],
                output="screen",
            )
        ],
    )

    return [servo_node, start_servo_call]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ur_type", default_value="ur3e", description="UR model (ur3, ur3e)"),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="Use simulation time"),
        DeclareLaunchArgument("description_package", default_value="ur3_workcell_description", description="Description package"),
        DeclareLaunchArgument("description_file", default_value="ur3e_robotiq.urdf.xacro", description="Description Xacro file"),
        DeclareLaunchArgument("moveit_config_package", default_value="ur3_workcell_description", description="MoveIt package"),
        DeclareLaunchArgument("moveit_config_file", default_value="ur_robotiq.srdf.xacro", description="SRDF Xacro file"),
        OpaqueFunction(function=launch_setup),
    ])
