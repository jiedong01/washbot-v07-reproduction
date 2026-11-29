"""Real-robot RTAB-Map mapping.

Consumes topics published by washbot_sight (RGB-D) plus C1 /scan and EKF /odom.
Does not launch the camera or lidar.

Parameters come from rtabmap_mapping.yaml loaded as a dict. Passing that YAML
as --params-file made rtabmap SIGSEGV on this board (exit -11); the dict path
matches the launch that previously ran.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('true', '1', 'yes')


def _load_mapping_params(yaml_path):
    with open(yaml_path, encoding='utf-8') as handle:
        loaded = yaml.safe_load(handle)
    return dict(loaded['rtabmap']['ros__parameters'])


def _launch_rtabmap(context, *args, **kwargs):
    mapping_share = get_package_share_directory('washbot_mapping')
    params = _load_mapping_params(
        os.path.join(mapping_share, 'config', 'rtabmap_mapping.yaml')
    )
    params['use_sim_time'] = _as_bool(
        LaunchConfiguration('use_sim_time').perform(context)
    )
    params['database_path'] = LaunchConfiguration('database_path').perform(context)
    params['approx_sync'] = _as_bool(
        LaunchConfiguration('approx_sync').perform(context)
    )
    params['frame_id'] = LaunchConfiguration('frame_id').perform(context)
    params['odom_topic'] = LaunchConfiguration('odom_topic').perform(context)
    scan_qos = LaunchConfiguration('scan_qos').perform(context)
    if scan_qos:
        if scan_qos not in ('0','1','2'):raise ValueError('scan_qos must be 0, 1 or 2')
        params['qos_scan'] = int(scan_qos)

    rgb_image_topic = LaunchConfiguration('rgb_image_topic').perform(context)
    depth_image_topic = LaunchConfiguration('depth_image_topic').perform(context)
    rgb_camera_info_topic = LaunchConfiguration(
        'rgb_camera_info_topic'
    ).perform(context)
    scan_topic = LaunchConfiguration('scan_topic').perform(context)
    odom_topic = params['odom_topic']

    return [
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[params],
            remappings=[
                ('rgb/image', rgb_image_topic),
                ('depth/image', depth_image_topic),
                ('rgb/camera_info', rgb_camera_info_topic),
                ('scan', scan_topic),
                ('odom', odom_topic),
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock (false for real robot)',
        ),
        DeclareLaunchArgument(
            'database_path',
            default_value=os.path.expanduser(
                '~/ros2_ws/maps/rtabmap/rtab_test.db'
            ),
            description='RTAB-Map database output path',
        ),
        DeclareLaunchArgument(
            'approx_sync',
            default_value='true',
            description='Approximate sync for RGB-D + scan + odom',
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='base_footprint',
            description='Robot base frame (matches EKF base_link_frame)',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/odom',
            description='Odometry topic consumed by RTAB-Map',
        ),
        DeclareLaunchArgument('scan_qos',default_value='',description='Optional RTAB scan QoS: 1 reliable, 2 best effort'),
        DeclareLaunchArgument(
            'rgb_image_topic',
            default_value='/washbot/camera/color/image_raw',
            description='RGB image from washbot_sight',
        ),
        DeclareLaunchArgument(
            'depth_image_topic',
            default_value='/washbot/camera/aligned_depth_to_color/image_raw',
            description='Aligned depth from washbot_sight',
        ),
        DeclareLaunchArgument(
            'rgb_camera_info_topic',
            default_value='/washbot/camera/color/camera_info',
            description='RGB CameraInfo from washbot_sight',
        ),
        DeclareLaunchArgument(
            'scan_topic',
            default_value='/scan',
            description='C1 stitched LaserScan',
        ),
        OpaqueFunction(function=_launch_rtabmap),
    ])
