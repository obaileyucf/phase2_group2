import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    description_share = get_package_share_directory("go1_description")
    hardware_share = get_package_share_directory("go1_hardware")
    robot_ip = LaunchConfiguration("robot_ip").perform(context)
    allow_actuation = LaunchConfiguration("allow_actuation").perform(context)
    activate_hardware = LaunchConfiguration("activate_hardware").perform(context).lower() == "true"
    start_effort_controller = LaunchConfiguration("start_effort_controller").perform(context).lower() == "true"
    if activate_hardware and allow_actuation.lower() != "true":
        raise RuntimeError("activate_hardware requires allow_actuation:=true because Go1 state feedback uses the low-level SDK exchange loop")
    if start_effort_controller and not activate_hardware:
        raise RuntimeError("start_effort_controller requires activate_hardware:=true")

    robot_description = xacro.process_file(
        os.path.join(description_share, "xacro", "robot.xacro"),
        mappings={
            "HARDWARE": "true",
            "ROBOT_IP": robot_ip,
            "ALLOW_ACTUATION": allow_actuation,
        },
    ).toxml()
    params = os.path.join(hardware_share, "config", "hardware_controllers.yaml")

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description, "use_sim_time": False}],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[{"robot_description": robot_description}, params],
            output="screen",
        ),
    ]
    if activate_hardware:
        nodes.append(Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
            output="screen",
        ))
    if activate_hardware and start_effort_controller:
        nodes.append(Node(
            package="controller_manager",
            executable="spawner",
            arguments=["go1_effort_controller", "--controller-manager", "/controller_manager"],
            output="screen",
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_ip", default_value="192.168.123.10"),
        DeclareLaunchArgument(
            "allow_actuation", default_value="false",
            description="Explicitly permit the low-level SDK write loop; this can affect the robot.",
        ),
        DeclareLaunchArgument(
            "activate_hardware", default_value="false",
            description="Activate ros2_control hardware and start joint state broadcaster.",
        ),
        DeclareLaunchArgument(
            "start_effort_controller", default_value="false",
            description="Also activate the torque controller; requires activate_hardware and allow_actuation:=true.",
        ),
        OpaqueFunction(function=setup),
    ])
