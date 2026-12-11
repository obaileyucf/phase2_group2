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
    local_ros = LaunchConfiguration("local_ros").perform(context).lower() == "true"
    ros_env = {}
    if local_ros:
        ros_env = {
            "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "FASTDDS_DEFAULT_PROFILES_FILE": os.path.join(hardware_share, "config", "local_dds.xml"),
            "FASTRTPS_DEFAULT_PROFILES_FILE": os.path.join(hardware_share, "config", "local_dds.xml"),
        }
    motor_side_pd = LaunchConfiguration("motor_side_pd").perform(context).lower()
    if motor_side_pd not in ("true", "false"):
        raise RuntimeError("motor_side_pd must be true or false")
    robot_ip = LaunchConfiguration("robot_ip").perform(context)
    allow_actuation = LaunchConfiguration("allow_actuation").perform(context)
    activate_hardware = LaunchConfiguration("activate_hardware").perform(context).lower() == "true"
    start_effort_controller = LaunchConfiguration("start_effort_controller").perform(context).lower() == "true"
    if start_effort_controller and not activate_hardware:
        raise RuntimeError("start_effort_controller requires activate_hardware:=true")

    robot_description = xacro.process_file(
        os.path.join(description_share, "xacro", "robot.xacro"),
        mappings={
            "HARDWARE": "true",
            "MOTOR_SIDE_PD": motor_side_pd,
            "ROBOT_IP": robot_ip,
            "ALLOW_ACTUATION": allow_actuation,
            "TEST_TORQUE_LIMIT": LaunchConfiguration("test_torque_limit").perform(context),
        },
    ).toxml()
    params = os.path.join(hardware_share, "config",
                          "hardware_impedance_controllers.yaml" if motor_side_pd == "true"
                          else "hardware_controllers.yaml")

    nodes = [
        Node(
            additional_env=ros_env,
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description, "use_sim_time": False}],
            output="screen",
        ),
        Node(
            additional_env=ros_env,
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[params],
            remappings=[("robot_description", "/robot_description")],
            output="screen",
        ),
    ]
    if activate_hardware:
        nodes.append(Node(
            additional_env=ros_env,
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
            output="screen",
        ))
    if activate_hardware and start_effort_controller:
        nodes.append(Node(
            additional_env=ros_env,
            package="controller_manager",
            executable="spawner",
            arguments=["go1_effort_controller", "--controller-manager", "/controller_manager"],
            output="screen",
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("motor_side_pd", default_value="false",
                              description="Experimental motor-side impedance path; default retains effort control."),
        DeclareLaunchArgument("local_ros", default_value="false",
                              description="Use loopback Fast DDS for ROS nodes on this computer (helps WSL mirrored networking)."),
        DeclareLaunchArgument("test_torque_limit", default_value="0.5",
                              description="Per-joint commanded torque cap in Nm for supported hardware testing."),
        DeclareLaunchArgument("robot_ip", default_value="192.168.123.10"),
        DeclareLaunchArgument(
            "allow_actuation", default_value="false",
            description="Permit outbound low-level motor packets. False keeps the hardware interface read-only.",
        ),
        DeclareLaunchArgument(
            "activate_hardware", default_value="false",
            description="Activate ros2_control hardware and start joint state broadcaster.",
        ),
        DeclareLaunchArgument(
            "start_effort_controller", default_value="false",
            description="Activate the torque controller; requires activate_hardware:=true. Motor output separately requires allow_actuation:=true.",
        ),
        OpaqueFunction(function=setup),
    ])
