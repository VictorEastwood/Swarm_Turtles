from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("chassis_control"), "config", "mecanum.yaml"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=default_config),
            Node(
                package="chassis_control",
                executable="mecanum_chassis_node",
                name="mecanum_chassis",
                output="screen",
                parameters=[LaunchConfiguration("config_file")],
            ),
        ]
    )
