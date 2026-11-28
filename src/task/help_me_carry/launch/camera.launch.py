import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.substitutions import FindPackageShare


def _load_vision_param(key, default):
    pkg_dir = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    params_path = os.path.join(pkg_dir, 'config', 'help_me_carry_params.yaml')
    try:
        with open(params_path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        val = data.get('vision', {}).get('ros__parameters', {}).get(key)
        if val is not None:
            return str(val)
    except Exception:
        pass
    return default


def generate_launch_description():
    default_bag_conf = _load_vision_param('bag_conf', '0.22')
    default_person_max_dist = _load_vision_param('person_max_dist', '3.0')

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_CONSOLE_OUTPUT_FORMAT', '[{severity}] {message}'),
        DeclareLaunchArgument('camera_fps', default_value='30.0', description='Camera frame rate (FPS)'),
        DeclareLaunchArgument('depth_minimum_distance', default_value='30.0', description='Minimum depth sensing distance (cm)'),
        DeclareLaunchArgument('image_stride', default_value='2', description='Publish preview image every N frames'),
        DeclareLaunchArgument('yolo_conf', default_value='0.35', description='YOLO confidence threshold'),
        DeclareLaunchArgument('bag_conf', default_value=default_bag_conf, description='Bag detection confidence threshold'),
        DeclareLaunchArgument('person_max_dist', default_value=default_person_max_dist, description='Maximum distance (m) to detect person'),
        DeclareLaunchArgument('debug_window', default_value='true', description='Show OpenCV preview visualization window'),
        DeclareLaunchArgument('mirror', default_value='false', description='Mirror display preview horizontally'),
        DeclareLaunchArgument('publish_yaw', default_value='true', description='Publish IMU yaw from ZED vision (default: true)'),
        DeclareLaunchArgument('yaw_360', default_value='true', description='Publish IMU yaw in 0-360 deg range (default: true)'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('athome_vision'),
                    'launch',
                    'vision.launch.py',
                ])
            ),
            launch_arguments={
                'task': 'help_me_carry',
                'camera_fps': LaunchConfiguration('camera_fps'),
                'publish_yaw': LaunchConfiguration('publish_yaw'),
                'yaw_360': LaunchConfiguration('yaw_360'),
                'enable_body_tracking': 'true',
                'enable_yolo': 'true',
                'enable_bag': 'true',
                'enable_drinks': 'false',
                'enable_chair': 'false',
                'yolo_conf': LaunchConfiguration('yolo_conf'),
                'bag_conf': LaunchConfiguration('bag_conf'),
                'person_max_dist': LaunchConfiguration('person_max_dist'),
                'debug_window': LaunchConfiguration('debug_window'),
                'mirror': LaunchConfiguration('mirror'),
                'depth_minimum_distance': LaunchConfiguration('depth_minimum_distance'),
            }.items(),
        ),
    ])
