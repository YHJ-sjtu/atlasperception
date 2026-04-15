from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')
    baudrate = LaunchConfiguration('baudrate')
    frame_rate = LaunchConfiguration('frame_rate')
    data_root = LaunchConfiguration('data_root')
    session_prefix = LaunchConfiguration('session_prefix')
    log_to_file = LaunchConfiguration('log_to_file')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/gas_sensor', description='Serial port'),
        DeclareLaunchArgument('baudrate', default_value='9600', description='Serial baudrate'),
        DeclareLaunchArgument('frame_rate', default_value='1.0', description='Publish rate (Hz)'),
        DeclareLaunchArgument('data_root', default_value='~/.ros/sensing_data/gas_sensor', description='Data root'),
        DeclareLaunchArgument('session_prefix', default_value='gas', description='Session prefix'),
        DeclareLaunchArgument('log_to_file', default_value='true', description='Log readings to file'),

        Node(
            package='gas_sensors_driver',
            executable='gas_sensors_node',
            name='gas_sensors_node',
            output='screen',
            parameters=[{
                'port': port,
                'baudrate': baudrate,
                'frame_rate': frame_rate,
                'data_root': data_root,
                'session_prefix': session_prefix,
                'log_to_file': log_to_file,
            }]
        )
    ])
