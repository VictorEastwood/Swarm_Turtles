from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyCH343USB1'),
        DeclareLaunchArgument('baud_rate', default_value='921600'),
        DeclareLaunchArgument('topic', default_value='/fmu/out/vehicle_odometry'),
        DeclareLaunchArgument('odometry_topic', default_value='/Odometry'),
        Node(
            package='micovio_driver', executable='micovio_driver_node',
            name='micovio_driver', output='screen',
            parameters=[
                PathJoinSubstitution([
                    get_package_share_directory('micovio_driver'), 'config', 'micovio.yaml']),
                {
                    'port': LaunchConfiguration('port'),
                    'baud_rate': ParameterValue(LaunchConfiguration('baud_rate'), value_type=int),
                    'topic': LaunchConfiguration('topic'),
                    'odometry_topic': LaunchConfiguration('odometry_topic'),
                },
            ],
        ),
    ])
