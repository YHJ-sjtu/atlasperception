from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    data_root = LaunchConfiguration('data_root')
    return LaunchDescription([
        DeclareLaunchArgument(
            'data_root',
            default_value='~/.ros/sensing_data',
            description='Root directory for sensing_data_manager sessions'
        ),
        Node(
            package='acoustic_imaging_driver',
            executable='acoustic_imaging_node',
            name='acoustic_imaging_node',
            output='screen',
            parameters=[{
                'data_root': data_root,
                'session_prefix': 'acoustic'
            }]
        ),
        Node(
            package='gas_sensors_driver',
            executable='gas_sensors_node',
            name='gas_sensors_node',
            output='screen',
            parameters=[{
                'data_root': data_root,
                'session_prefix': 'gas'
            }]
        ),
        Node(
            package='nir_camera_driver',
            executable='nir_camera_node',
            name='nir_camera_node',
            output='screen',
            parameters=[{
                'data_root': data_root,
                'session_prefix': 'nir'
            }]
        ),
        Node(
            package='atlas_meter',
            executable='atlas_meter_node',
            name='atlas_meter_node',
            output='screen',
            parameters=[{
                'data_root': data_root,
                'session_prefix': 'meter'
            }]
        ),
        Node(
            package='atlas_abnormal_detect',
            executable='abnormal_detect_node',
            name='abnormal_detect_mm_node',
            output='screen',
            parameters=[{
                'data_root': data_root,
                'session_prefix': 'abnormal_mm'
            }]
        ),
        Node(
            package='atlas_abnormal_detect_photo',
            executable='abnormal_detect_node',
            name='abnormal_detect_photo_node',
            output='screen',
            parameters=[{
                'data_root': data_root,
                'session_prefix': 'abnormal_photo'
            }]
        ),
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
