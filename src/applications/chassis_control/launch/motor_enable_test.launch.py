from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("chassis_control"), "config", "motor_enable_test.yaml"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=default_config),
            Node(
                package="chassis_control",
                executable="motor_enable_test_node",
                name="motor_enable_test",
                output="screen",
                parameters=[LaunchConfiguration("config_file")],
            ),
        ]
    )
