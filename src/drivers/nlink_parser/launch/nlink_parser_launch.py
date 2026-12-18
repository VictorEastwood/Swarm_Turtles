from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='nlink_parser',
            executable='nlink_parser_node',  # 与 CMakeLists.txt 中的可执行文件名称一致
            name='nlink_parser',
            output='screen',
            parameters=[{
                'port_name': '/dev/ttyCH343USB3',
                'baud_rate': 921600
            }]
        )
    ])
