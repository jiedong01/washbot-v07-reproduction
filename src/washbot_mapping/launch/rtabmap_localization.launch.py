import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _validate_database(context):
    database_path = LaunchConfiguration('database_path').perform(context).strip()
    if not database_path:
        raise RuntimeError(
            'RTAB-Map localization requires database_path to an existing .db. '
            'Build one with rtabmap_mapping.launch.py or rtabmap_rgbd.launch.py; '
            'SLAM Toolbox posegraph files cannot be loaded.'
        )
    if not os.path.isfile(database_path):
        raise RuntimeError(
            'RTAB-Map localization database is missing: ' + database_path
        )
    return []


def generate_launch_description():
    mapping_share = get_package_share_directory('washbot_mapping')
    use_sim_time = LaunchConfiguration('use_sim_time')
    database_path = LaunchConfiguration('database_path')
    odom_topic = LaunchConfiguration('odom_topic')
    rgb_image_topic = LaunchConfiguration('rgb_image_topic')
    depth_image_topic = LaunchConfiguration('depth_image_topic')
    rgb_camera_info_topic = LaunchConfiguration('rgb_camera_info_topic')
    scan_topic = LaunchConfiguration('scan_topic')
    localization_params = os.path.join(
        mapping_share, 'config', 'rtabmap_localization.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the ROS simulation clock',
        ),
        DeclareLaunchArgument(
            'database_path',
            default_value='',
            description='Existing RTAB-Map .db produced by a prior mapping run',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/odom',
            description='Odometry topic consumed by RTAB-Map',
        ),
        DeclareLaunchArgument(
            'rgb_image_topic',
            default_value='/camera/rgb/image_raw',
            description='RGB image for RTAB-Map (sim default; real OAK-D TBD)',
        ),
        DeclareLaunchArgument(
            'depth_image_topic',
            default_value='/camera/depth/image_raw',
            description='Depth image for RTAB-Map',
        ),
        DeclareLaunchArgument(
            'rgb_camera_info_topic',
            default_value='/camera/rgb/camera_info',
            description='RGB CameraInfo for RTAB-Map',
        ),
        DeclareLaunchArgument(
            'scan_topic',
            default_value='/scan',
            description='C1 stitched LaserScan for 2D grid and ICP',
        ),
        OpaqueFunction(function=_validate_database),
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[
                localization_params,
                {
                    'use_sim_time': use_sim_time,
                    'database_path': database_path,
                    'odom_topic': odom_topic,
                },
            ],
            remappings=[
                ('rgb/image', rgb_image_topic),
                ('depth/image', depth_image_topic),
                ('rgb/camera_info', rgb_camera_info_topic),
                ('scan', scan_topic),
                ('odom', odom_topic),
            ],
        ),
    ])
