import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('washbot_sight')
    default_config = os.path.join(share, 'config', 'oak_usb2_rgbd.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        Node(
            package='washbot_sight',
            executable='oak_usb2_rgbd_node',
            name='oak_usb2_rgbd',
            output='screen',
            parameters=[LaunchConfiguration('config')],
            sigterm_timeout='15',
            sigkill_timeout='10',
        ),
    ])
