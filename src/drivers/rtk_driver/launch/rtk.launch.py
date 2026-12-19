"""Launch the UM982 serial receiver with the existing PX4 GPS interface."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Expose serial settings and clockwise ANT1-to-ANT2 offset from forward."""
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyCH343USB0'),
        DeclareLaunchArgument('baud_rate', default_value='115200'),
        DeclareLaunchArgument('topic', default_value='/fmu/out/vehicle_gps_position'),
        DeclareLaunchArgument(
            'heading_offset_deg', default_value='0.0',
            description='ANT1 to ANT2 clockwise from forward, in degrees (right = 90)'),
        Node(
            package='rtk_driver', executable='rtk_driver_node',
            name='rtk_driver', output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baud_rate': ParameterValue(LaunchConfiguration('baud_rate'), value_type=int),
                'topic': LaunchConfiguration('topic'),
                'heading_offset_deg': ParameterValue(
                    LaunchConfiguration('heading_offset_deg'), value_type=float),
            }],
        ),
    ])
