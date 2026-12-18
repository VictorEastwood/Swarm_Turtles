from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    return LaunchDescription([
        # 定义启动参数
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/Odometry',
            description='输入 Odometry 话题名称'
        ),
        DeclareLaunchArgument(
            'dt_topic',
            default_value='nlink_linktrack_data_transmission',
            description='输出数据传输话题名称'
        ),
        DeclareLaunchArgument(
            'frame2_max_age_ms',
            default_value='150',
            description='本机 UWB 帧从解析器发布到 Data_Trans 组包的最大年龄（毫秒）'
        ),
        
        # 启动 nlink_dt_node
        Node(
            package='data_trans',
            executable='nlink_dt_node',
            name='nlink_dt_node',
            output='screen',
            parameters=[{
                'odom_topic': LaunchConfiguration('odom_topic'),
                'dt_topic': LaunchConfiguration('dt_topic'),
                'frame2_max_age_ms': ParameterValue(
                    LaunchConfiguration('frame2_max_age_ms'), value_type=int),
            }],
        )
    ])
