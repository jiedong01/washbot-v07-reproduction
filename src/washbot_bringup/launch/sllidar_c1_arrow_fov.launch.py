"""Launch C1 sllidar with arrow-FOV stitch to a single 180° /scan."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    lidar_share = get_package_share_directory('sllidar_ros2')
    serial_port = LaunchConfiguration('serial_port')
    serial_baudrate = LaunchConfiguration('serial_baudrate')
    frame_id = LaunchConfiguration('frame_id')

    sllidar = GroupAction([
        SetRemap(src='scan', dst='scan_raw'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(lidar_share, 'launch', 'sllidar_c1_launch.py')
            ),
            launch_arguments={
                'serial_port': serial_port,
                'serial_baudrate': serial_baudrate,
                'frame_id': frame_id,
            }.items(),
        ),
    ])

    stitch = Node(
        package='washbot_bringup',
        executable='scan_fov_stitch',
        name='scan_fov_stitch',
        output='screen',
        parameters=[{
            'input_topic': '/scan_raw',
            'output_topic': '/scan',
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyUSB0',
            description='C1 serial device path',
        ),
        DeclareLaunchArgument(
            'serial_baudrate',
            default_value='460800',
            description='C1 UART baudrate',
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='rplidar_link',
            description='LaserScan frame_id (must match TF after yaw+pi)',
        ),
        sllidar,
        stitch,
    ])
