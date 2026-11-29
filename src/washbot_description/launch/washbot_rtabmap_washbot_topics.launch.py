"""Deprecated shim. Prefer ros2 launch washbot_mapping rtabmap_mapping.launch.py."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        LogInfo(
            msg=(
                '[deprecated] washbot_rtabmap_washbot_topics.launch.py → '
                'ros2 launch washbot_mapping rtabmap_mapping.launch.py'
            )
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock (false for real robot)',
        ),
        DeclareLaunchArgument(
            'database_path',
            default_value='/home/sunrise/ros2_ws/maps/rtabmap/rtab_test.db',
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
            description='Robot base frame for RTAB-Map',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/odom',
            description='Odometry topic',
        ),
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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('washbot_mapping'),
                    'launch',
                    'rtabmap_mapping.launch.py',
                ])
            ),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'database_path': LaunchConfiguration('database_path'),
                'approx_sync': LaunchConfiguration('approx_sync'),
                'frame_id': LaunchConfiguration('frame_id'),
                'odom_topic': LaunchConfiguration('odom_topic'),
                'rgb_image_topic': LaunchConfiguration('rgb_image_topic'),
                'depth_image_topic': LaunchConfiguration('depth_image_topic'),
                'rgb_camera_info_topic': LaunchConfiguration('rgb_camera_info_topic'),
                'scan_topic': LaunchConfiguration('scan_topic'),
            }.items(),
        ),
    ])
