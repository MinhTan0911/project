from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('ar4_perception')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('template_dir', default_value='/home/tan/f_project/models/milk'),
        DeclareLaunchArgument('background_path', default_value='',
                              description='empty-bin color frame; empty disables background subtraction'),
        Node(package='ar4_perception', executable='sift_detector_node',
             name='sift_detector', output='screen',
             parameters=[str(config / 'sift_detection.yaml'),
                         {'template_dir': LaunchConfiguration('template_dir'),
                          'background_path': LaunchConfiguration('background_path')}]),
    ])
