from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_logger(context):
    parameters = {
        "odometry_topic": LaunchConfiguration("odometry_topic"),
        "node_frame2_topic": LaunchConfiguration("node_frame2_topic"),
        "rtk_topic": LaunchConfiguration("rtk_topic"),
    }
    output_root = LaunchConfiguration("output_root").perform(context)
    if output_root:
        parameters["output_root"] = ParameterValue(output_root, value_type=str)
    return [
        Node(
            package="data_logger",
            executable="continuous_logger_node",
            name="continuous_logger",
            output="screen",
            parameters=[parameters],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "output_root", default_value="", description="Override the domain-based log path."
            ),
            DeclareLaunchArgument("odometry_topic", default_value="/Odometry"),
            DeclareLaunchArgument(
                "node_frame2_topic", default_value="nlink_linktrack_nodeframe2"
            ),
            DeclareLaunchArgument(
                "rtk_topic", default_value="/fmu/out/vehicle_gps_position"
            ),
            OpaqueFunction(function=_launch_logger),
        ]
    )
