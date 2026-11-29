from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    share = get_package_share_directory('washbot_sight')
    keyframe_config = os.path.join(share, 'config', 'tagged_keyframe.yaml')
    wheel_config = os.path.join(share, 'config', 'wheel_stop.yaml')
    default_model_config = os.path.join(share, 'config.json')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=keyframe_config),
        DeclareLaunchArgument('wheel_config', default_value=wheel_config),
        DeclareLaunchArgument('model_config', default_value=default_model_config),
        Node(
            package='washbot_sight',
            executable='tagged_keyframe_node',
            name='tagged_keyframe_node',
            output='screen',
            parameters=[
                LaunchConfiguration('config'),
                {'config_path': LaunchConfiguration('model_config')},
            ],
        ),
        Node(
            package='washbot_sight',
            executable='wheel_stop_node',
            name='wheel_stop_node',
            output='screen',
            parameters=[LaunchConfiguration('wheel_config')],
        ),
    ])
