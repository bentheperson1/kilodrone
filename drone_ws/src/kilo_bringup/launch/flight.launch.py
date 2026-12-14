from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_file_arg = DeclareLaunchArgument("config_file")

    mavsdk_bridge = Node(
        package="kilo_flight",
        executable="mavsdk_bridge",
        name="mavsdk_bridge",
        parameters=[LaunchConfiguration("config_file")],
        output="screen",
        emulate_tty=True
    )

    return LaunchDescription([
        config_file_arg,
        mavsdk_bridge
    ])