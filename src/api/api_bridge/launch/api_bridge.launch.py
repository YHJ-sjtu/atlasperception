from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')
    data_root = LaunchConfiguration('data_root')
    session_prefix = LaunchConfiguration('session_prefix')

    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='0.0.0.0', description='API host'),
        DeclareLaunchArgument('port', default_value='8080', description='API port'),
        DeclareLaunchArgument('data_root', default_value='~/.ros/sensing_data', description='Data root'),
        DeclareLaunchArgument('session_prefix', default_value='api_bridge', description='Session prefix'),

        Node(
            package='api_bridge',
            executable='api_bridge_node',
            name='api_bridge_node',
            output='screen',
            parameters=[{
                'host': host,
                'port': port,
                'data_root': data_root,
                'session_prefix': session_prefix,
            }]
        )
    ])
