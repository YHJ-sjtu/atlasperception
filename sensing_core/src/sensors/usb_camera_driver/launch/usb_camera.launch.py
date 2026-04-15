from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
    DeclareLaunchArgument('device', default_value='/dev/my_camera', description='Camera device index or path'),
    DeclareLaunchArgument('frame_rate', default_value='10.0', description='Target FPS'),
    DeclareLaunchArgument('width', default_value='640', description='Capture width'),
    DeclareLaunchArgument('height', default_value='360', description='Capture height'),
        DeclareLaunchArgument('frame_id', default_value='usb_camera', description='Frame ID'),
        DeclareLaunchArgument('pixel_format', default_value='MJPG', description='Pixel format: MJPG/YUYV/NV12'),
        DeclareLaunchArgument('topic_image', default_value='usb_camera/image', description='Image topic'),
        DeclareLaunchArgument('topic_alive', default_value='usb_camera/alive', description='Alive topic'),
        DeclareLaunchArgument('heartbeat_timeout', default_value='2.0', description='Seconds before marking dead'),
        DeclareLaunchArgument('heartbeat_period', default_value='0.5', description='Alive check period'),
    
        Node(
            package='usb_camera_driver',
            executable='usb_camera_node',
            name='usb_camera_node',
            output='screen',
            parameters=[{
                'device': LaunchConfiguration('device'),
                'frame_rate': LaunchConfiguration('frame_rate'),
                'width': LaunchConfiguration('width'),
                'height': LaunchConfiguration('height'),
                'frame_id': LaunchConfiguration('frame_id'),
                'pixel_format': LaunchConfiguration('pixel_format'),
                'topic_image': LaunchConfiguration('topic_image'),
                'topic_alive': LaunchConfiguration('topic_alive'),
                'heartbeat_timeout': LaunchConfiguration('heartbeat_timeout'),
                'heartbeat_period': LaunchConfiguration('heartbeat_period'),
            }]
        )
    ])
