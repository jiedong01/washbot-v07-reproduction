"""Launch the independent WashBot product API gateway."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('washbot_api'),
        'config',
        'api.yaml',
    )
    config_file = LaunchConfiguration('config_file')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='washbot_api YAML configuration path',
        ),
        Node(
            package='washbot_api',
            executable='washbot_api',
            name='washbot_api',
            output='screen',
            arguments=['--config', config_file],
            respawn=True,
            respawn_delay=3.0,
        ),
    ])
