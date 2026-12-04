from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


CAMERA_WORLD = Path('/home/tan/f_project/data/calib/camera_world.yaml')  # world -> camera_link (until hand-eye)


def generate_launch_description():
    config = Path(get_package_share_directory('ar4_perception')) / 'config'
    arg = LaunchConfiguration
    tf = []
    if CAMERA_WORLD.exists():  # without it the camera tree (camera_link -> optical frames) stays unattached
        c = yaml.safe_load(CAMERA_WORLD.read_text())
        # the driver already parents the optical frames; a hand-eye result (-> *_optical_frame) must be converted first
        assert c['child'] == 'camera_link', f"{CAMERA_WORLD}: child must be camera_link, got {c['child']}"
        tf = [Node(package='tf2_ros', executable='static_transform_publisher', name='camera_world_tf',
                   arguments=[a for k, v in zip(('--x', '--y', '--z', '--qx', '--qy', '--qz', '--qw'), c['xyz'] + c['xyzw'])
                              for a in (k, str(v))] + ['--frame-id', c['parent'], '--child-frame-id', c['child']])]
    return LaunchDescription(tf + [
        DeclareLaunchArgument('template_dir', default_value='/home/tan/f_project/models/milk'),
        DeclareLaunchArgument('model_ply', default_value='/home/tan/f_project/models/milk_box_180_color/milk_box_180_color.ply'),
        DeclareLaunchArgument('background_path', default_value=''),
        DeclareLaunchArgument('ppf_enable', default_value='false'),
        Node(package='ar4_perception', executable='pipeline_node', name='ar4_pipeline', output='screen',
             parameters=[str(config / 'pipeline.yaml'),
                         {'template_dir': arg('template_dir'), 'model_ply': arg('model_ply'),
                          'background_path': arg('background_path'), 'ppf_enable': arg('ppf_enable')}],
             # astra_pro_jazzy.launch.py: colour on rgb/*; run it with depth_registration:=true (depth on the colour
             # grid, its depth camera_info K is NaN -> both infos come from the calibrated colour camera).
             remappings=[('color/image_raw', '/camera/rgb/image_raw'),
                         ('depth/image_raw', '/camera/depth/image_raw'),
                         ('color/camera_info', '/camera/rgb/camera_info'),
                         ('depth/camera_info', '/camera/rgb/camera_info')]),
    ])
