from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    pipeline_script = LaunchConfiguration('pipeline_script')
    meter_model = LaunchConfiguration('meter_model')
    device_id = LaunchConfiguration('device_id')
    trigger_topic = LaunchConfiguration('trigger_topic')
    pose_topic = LaunchConfiguration('pose_topic')
    camera_topic = LaunchConfiguration('camera_topic')
    data_root = LaunchConfiguration('data_root')
    session_prefix = LaunchConfiguration('session_prefix')
    output_dir = LaunchConfiguration('output_dir')

    default_pkg_path = Path(__file__).resolve().parent.parent

    return LaunchDescription([
        DeclareLaunchArgument('pipeline_script', default_value=str(default_pkg_path / 'pipeline.py'), description='Pipeline script'),
        DeclareLaunchArgument('meter_model', default_value=str(default_pkg_path / 'models_om' / 'meter_detect.om'), description='Meter model path'),
        DeclareLaunchArgument('device_id', default_value='0', description='Device ID'),
        DeclareLaunchArgument('trigger_topic', default_value='meter_task_flag', description='Trigger topic'),
        DeclareLaunchArgument('pose_topic', default_value='robot_pose', description='Pose topic'),
        DeclareLaunchArgument('camera_topic', default_value='thermal_camera/visible_image', description='Camera topic'),
        DeclareLaunchArgument('data_root', default_value='~/.ros/sensing_data/atlas_meter', description='Data root'),
        DeclareLaunchArgument('session_prefix', default_value='meter', description='Session prefix'),
        DeclareLaunchArgument('output_dir', default_value='', description='Optional output dir override'),

        Node(
            package='atlas_meter',
            executable='atlas_meter_node',
            name='atlas_meter_node',
            output='screen',
            parameters=[{
                'pipeline_script': pipeline_script,
                'meter_model': meter_model,
                'device_id': device_id,
                'trigger_topic': trigger_topic,
                'pose_topic': pose_topic,
                'camera_topic': camera_topic,
                'data_root': data_root,
                'session_prefix': session_prefix,
                'output_dir': output_dir,
            }]
        )
    ])
