from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "receiver_id": "-1",
        "odom_dist_topic": "robot_odom_dist",
        "node_frame2_topic": "nlink_linktrack_nodeframe2",
        "queue_capacity": "1000",
        "commit_period_ms": "50",
        "commit_interval": "100",
    }
    integer_parameters = {"receiver_id", "queue_capacity", "commit_period_ms", "commit_interval"}

    def launch_logger(context):
        parameters = {
            name: ParameterValue(LaunchConfiguration(name), value_type=int)
            if name in integer_parameters else LaunchConfiguration(name)
            for name in defaults
        }
        output_root = LaunchConfiguration("output_root").perform(context)
        if output_root:
            parameters["output_root"] = ParameterValue(output_root, value_type=str)
        return [Node(
            package="data_logger",
            executable="odom_dist_continuous_logger_node",
            name="odom_dist_continuous_logger",
            output="screen",
            parameters=[parameters],
        )]

    return LaunchDescription(
        [DeclareLaunchArgument(
            "output_root", default_value="", description="Override the domain-based log path."
        )]
        + [DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()]
        + [OpaqueFunction(function=launch_logger)]
    )
