"""One turtle: three local drivers and a single Wi-Fi observation stream."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def number(key):
        return ParameterValue(LaunchConfiguration(key), value_type=int)

    return LaunchDescription([
        DeclareLaunchArgument('domain_id', default_value=EnvironmentVariable(
            'ROS_DOMAIN_ID', default_value='129')),
        DeclareLaunchArgument('uwb_port', default_value='/dev/ttyCH343USB3'),
        DeclareLaunchArgument('vio_port', default_value='/dev/ttyCH343USB1'),
        DeclareLaunchArgument('rtk_port', default_value='/dev/ttyCH343USB0'),
        DeclareLaunchArgument('odom_max_age_ms', default_value='100'),
        DeclareLaunchArgument('rtk_max_age_ms', default_value='300'),
        DeclareLaunchArgument('heading_offset_deg', default_value='0.0'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        Node(package='nlink_parser', executable='nlink_parser_node', output='screen',
             parameters=[{'port_name': LaunchConfiguration('uwb_port'),
                          'enable_data_transmission': False}]),
        Node(package='micovio_driver', executable='micovio_driver_node', output='screen',
             parameters=[{'port': LaunchConfiguration('vio_port')}]),
        Node(package='rtk_driver', executable='rtk_driver_node', output='screen',
             parameters=[{'port': LaunchConfiguration('rtk_port'),
                          'heading_offset_deg': ParameterValue(
                              LaunchConfiguration('heading_offset_deg'), value_type=float)}]),
        Node(package='turtle_observation', executable='turtle_observation_node', output='screen',
             parameters=[{'odom_max_age_ms': number('odom_max_age_ms'),
                          'rtk_max_age_ms': number('rtk_max_age_ms')}]),
    ])
