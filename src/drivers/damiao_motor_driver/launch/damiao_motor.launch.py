import os
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = "damiao_motor_driver"


def launch_driver(context):
    config = LaunchConfiguration("config_file").perform(context)
    override = LaunchConfiguration("can_interface").perform(context)
    checker = os.path.join(get_package_prefix(PACKAGE), "lib", PACKAGE, "configure_can")
    command = [checker, "--check", "--config", config]
    parameters = [config]
    if override:
        command.extend(["--interface", override])
        parameters.append({"can_interface_override": override})
    # Never reconfigure a live bus from the ROS node.
    subprocess.run(command, check=True)
    return [Node(
        package=PACKAGE,
        executable="damiao_motor_driver_node",
        name=PACKAGE,
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=parameters,
    )]


def generate_launch_description():
    default = os.environ.get("DAMIAO_CONFIG_FILE", os.path.join(
        get_package_share_directory(PACKAGE), "config", "motors.yaml"))
    return LaunchDescription([
        DeclareLaunchArgument("can_interface", default_value=""),
        DeclareLaunchArgument("namespace", default_value="damiao"),
        DeclareLaunchArgument("config_file", default_value=default),
        OpaqueFunction(function=launch_driver),
    ])
