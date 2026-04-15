from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    """Bringup for API-only machine (only api_bridge)."""

    namespace = LaunchConfiguration('namespace')
    data_root = LaunchConfiguration('data_root')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='robot_1',
            description='ROS namespace for all API nodes'
        ),
        DeclareLaunchArgument(
            'data_root',
            default_value='~/.ros/sensing_data',
            description='Root directory for sensing_data_manager sessions'
        ),
        GroupAction([
            PushRosNamespace(namespace),
            Node(
                package='api_bridge',
                executable='api_bridge_node',
                name='api_bridge_node',
                output='screen',
                parameters=[{
                    'data_root': data_root,
                    'session_prefix': 'api'
                }]
            ),
        ])
    ])
