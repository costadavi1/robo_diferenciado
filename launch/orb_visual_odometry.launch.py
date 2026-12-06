import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('robo_diferenciado')
    default_params = os.path.join(pkg, 'config', 'orb_vo.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        Node(
            package='robo_diferenciado',
            executable='orb_vo',
            name='orb_visual_odometry',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'image_topic': LaunchConfiguration('image_topic'),
                    'camera_info_topic': LaunchConfiguration('camera_info_topic'),
                },
            ],
        ),
    ])
