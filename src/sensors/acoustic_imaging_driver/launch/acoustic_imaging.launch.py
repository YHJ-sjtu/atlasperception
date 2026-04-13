from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    dev_ip = LaunchConfiguration('dev_ip')
    username = LaunchConfiguration('username')
    password = LaunchConfiguration('password')
    topic = LaunchConfiguration('topic')
    save_raw_images = LaunchConfiguration('save_raw_images')
    save_dir = LaunchConfiguration('save_dir')
    data_root = LaunchConfiguration('data_root')
    session_prefix = LaunchConfiguration('session_prefix')

    return LaunchDescription([
        DeclareLaunchArgument('dev_ip', default_value='192.168.1.64', description='Camera IP'),
        DeclareLaunchArgument('username', default_value='admin', description='Device username'),
        DeclareLaunchArgument('password', default_value='Ship121!', description='Device password'),
        DeclareLaunchArgument('topic', default_value='acoustic_imaging', description='Publish topic'),
        DeclareLaunchArgument('save_raw_images', default_value='false', description='Save raw frames'),
        DeclareLaunchArgument('save_dir', default_value='', description='Optional raw save dir'),
        DeclareLaunchArgument('data_root', default_value='~/.ros/sensing_data/acoustic_imaging', description='Data root for DataManager'),
        DeclareLaunchArgument('session_prefix', default_value='acoustic', description='Session prefix'),

        Node(
            package='acoustic_imaging_driver',
            executable='acoustic_imaging_node',
            name='acoustic_imaging_node',
            output='screen',
            parameters=[{
                'dev_ip': dev_ip,
                'username': username,
                'password': password,
                'topic': topic,
                'save_raw_images': save_raw_images,
                'save_dir': save_dir,
                'data_root': data_root,
                'session_prefix': session_prefix,
            }]
        )
    ])
