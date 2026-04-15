from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pipeline_script = LaunchConfiguration('pipeline_script')
    model_path = LaunchConfiguration('model_path')
    device_id = LaunchConfiguration('device_id')
    trigger_topic = LaunchConfiguration('trigger_topic')
    pose_topic = LaunchConfiguration('pose_topic')
    camera_topic = LaunchConfiguration('camera_topic')
    data_root = LaunchConfiguration('data_root')
    session_prefix = LaunchConfiguration('session_prefix')
    output_dir = LaunchConfiguration('output_dir')

    pkg_dir = Path(get_package_share_directory('atlas_abnormal_detect_photo'))

    return LaunchDescription([
        DeclareLaunchArgument('pipeline_script', default_value=str(pkg_dir / 'main.py'), description='Pipeline script'),
        DeclareLaunchArgument('model_path', default_value=str(pkg_dir / 'abnormal_detect.om'), description='Model path'),
        DeclareLaunchArgument('device_id', default_value='0', description='Device ID'),
        DeclareLaunchArgument('trigger_topic', default_value='abnormal_photo_task_flag', description='Trigger topic'),
        DeclareLaunchArgument('pose_topic', default_value='robot_pose', description='Pose topic'),
        DeclareLaunchArgument('camera_topic', default_value='thermal_camera/visible_image', description='Camera topic'),
        DeclareLaunchArgument('data_root', default_value='~/.ros/sensing_data', description='Data root'),
        DeclareLaunchArgument('session_prefix', default_value='abnormal_photo', description='Session prefix'),
        DeclareLaunchArgument('output_dir', default_value='', description='Optional output dir override'),

        Node(
            package='atlas_abnormal_detect_photo',
            executable='abnormal_detect_node',
            name='abnormal_detect_photo_node',
            output='screen',
            parameters=[{
                'pipeline_script': pipeline_script,
                'model_path': model_path,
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
