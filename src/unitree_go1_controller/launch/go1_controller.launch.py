from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gait = LaunchConfiguration("gait")
    return LaunchDescription([
        DeclareLaunchArgument(
            "gait",
            default_value="trot",
            description="Custom gait profile: walk, trot, canter, gallop, or gallop_rotary",
        ),
        Node(
            package="go1_gazebo",
            executable="junior_ctrl",
            name="go1_custom_gait_controller",
            output="screen",
            parameters=[{
                "gait": gait,
                "platform": "real",
                "use_sim_time": False,
            }],
        ),
    ])
