from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def include_subsystem(name, config_file):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("kilo_bringup"), "launch", f"{name}.launch.py"])
        ),
        launch_arguments={"config_file": config_file}.items()
    )


def generate_launch_description():
    namespace_arg = DeclareLaunchArgument("namespace", default_value="kilo")
    config_arg = DeclareLaunchArgument("config", default_value="kilo.yaml")

    config_file = PathJoinSubstitution([FindPackageShare("kilo_bringup"), "config", LaunchConfiguration("config")])

    subsystems = GroupAction([
        PushRosNamespace(LaunchConfiguration("namespace")),
        include_subsystem("flight", config_file),
        # include_subsystem("vision", config_file),
        # include_subsystem("nav", config_file),
    ])

    return LaunchDescription([
        namespace_arg,
        config_arg,
        subsystems
    ])