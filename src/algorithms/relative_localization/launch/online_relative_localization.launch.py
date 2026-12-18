import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('relative_localization'),
        'config', 'online_relative_localization.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('algorithm', default_value='v2_huber_graph_3d'),
        Node(
            package='relative_localization',
            executable='initial_relative_pose_solver_node',
            name='initial_relative_pose_solver',
            namespace=LaunchConfiguration('namespace'),
            parameters=[LaunchConfiguration('config'),
                        {'algorithm': LaunchConfiguration('algorithm')}],
            output='screen'),
    ])
