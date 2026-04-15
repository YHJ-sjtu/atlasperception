from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    binary_path = LaunchConfiguration('binary_path')
    capture_interval = LaunchConfiguration('capture_interval')
    frame_id = LaunchConfiguration('frame_id')
    data_root = LaunchConfiguration('data_root')
    session_prefix = LaunchConfiguration('session_prefix')

    default_binary = PathJoinSubstitution([
        FindPackageShare('nir_camera_driver'),
        '..',
        'lib',
        'nir_camera_driver',
        'nir_camera_capture'
    ])

    return LaunchDescription([
        DeclareLaunchArgument('binary_path', default_value=default_binary, description='Capture binary path'),
    DeclareLaunchArgument('capture_interval', default_value='1.0', description='Capture interval (s)'),
        DeclareLaunchArgument('frame_id', default_value='nir_camera', description='Frame ID'),
        DeclareLaunchArgument('data_root', default_value='~/.ros/sensing_data/nir_camera', description='Data root'),
        DeclareLaunchArgument('session_prefix', default_value='nir', description='Session prefix'),

        Node(
            package='nir_camera_driver',
            executable='nir_camera_node',
            name='nir_camera_node',
            output='screen',
            parameters=[{
                'binary_path': binary_path,
                'capture_interval': capture_interval,
                'frame_id': frame_id,
                'data_root': data_root,
                'session_prefix': session_prefix,
            }]
        )
    ])
