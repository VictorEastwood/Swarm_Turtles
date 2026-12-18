import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('relative_localization'),
        'config', 'online_relative_localization.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('run_dir', description='Closed OdomDist run directory'),
        DeclareLaunchArgument('result_dir', default_value=''),
        DeclareLaunchArgument('algorithm', default_value='v2_huber_graph_3d'),
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument('namespace', default_value='replay'),
        DeclareLaunchArgument('speed', default_value='1.0', description='0 runs without pacing'),
        Node(
            package='relative_localization',
            executable='initial_relative_pose_solver_node',
            name='initial_relative_pose_solver',
            namespace=LaunchConfiguration('namespace'),
            parameters=[LaunchConfiguration('config'), {
                'algorithm': LaunchConfiguration('algorithm'),
                'run_dir': ParameterValue(LaunchConfiguration('run_dir'), value_type=str),
                'result_dir': ParameterValue(LaunchConfiguration('result_dir'), value_type=str),
                'speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
            }],
            output='screen'),
    ])
