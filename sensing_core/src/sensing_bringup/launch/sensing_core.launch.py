from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    """Bringup for sensing stack on 单机 (sensors + function)."""

    namespace = LaunchConfiguration('namespace')
    data_root = LaunchConfiguration('data_root')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='robot_1',
            description='ROS namespace for all sensing nodes (sensors + function)'
        ),
        DeclareLaunchArgument(
            'data_root',
            default_value='~/.ros/sensing_data',
            description='Root directory for sensing_data_manager sessions'
        ),
        GroupAction([
            PushRosNamespace(namespace),

            # Sensors
            Node(
                package='acoustic_imaging_driver',
                executable='acoustic_imaging_node',
                name='acoustic_imaging_node',
                output='screen',
                parameters=[{
                    'data_root': data_root,
                    'session_prefix': 'acoustic',
                    'publish_compressed': False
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
                    'session_prefix': 'nir',
                    'publish_compressed': False,
                    'timing_enabled': True,
                    'timing_interval': 5.0
                }]
            ),

            # Function
            Node(
                package='atlas_meter',
                executable='atlas_meter_node',
                name='atlas_meter_node',
                output='screen',
                parameters=[{
                    'data_root': data_root,
                    'session_prefix': 'meter',
                    'use_compressed': False
                }]
            ),
            Node(
                package='atlas_abnormal_detect',
                executable='abnormal_detect_node',
                name='abnormal_detect_mm_node',
                output='screen',
                parameters=[{
                    'data_root': data_root,
                    'session_prefix': 'abnormal_mm',
                    'use_compressed': False
                }]
            ),
            Node(
                package='atlas_abnormal_detect_photo',
                executable='abnormal_detect_node',
                name='abnormal_detect_photo_node',
                output='screen',
                parameters=[{
                    'data_root': data_root,
                    'session_prefix': 'abnormal_photo',
                    'use_compressed': False
                }]
            ),
        ])
    ])
