from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    share = get_package_share_directory('washbot_sight')
    default_config = os.path.join(share, 'config', 'vision_geometry.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        Node(
            package='washbot_sight',
            executable='vehicle_polygon_extractor',
            name='vehicle_polygon_extractor',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
    ])
