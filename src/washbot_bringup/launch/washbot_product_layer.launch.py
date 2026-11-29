"""
Launch product-layer nodes (task / waypoint / patrol / aggregator).

Does not unlock the motion chain. Patrol may run with plan_only:=true for
interface validation without Nav2 motion.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    data_dir = LaunchConfiguration('data_dir')
    config_file = LaunchConfiguration('config_file')
    plan_only = LaunchConfiguration('plan_only')
    start_api = LaunchConfiguration('start_api')
    api_config_file = LaunchConfiguration('api_config_file')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'data_dir',
                default_value='/home/sunrise/washbot_data/waypoints',
            ),
            DeclareLaunchArgument(
                'config_file',
                default_value=(
                    '/home/sunrise/ros2_ws/src/washbot_decision/'
                    'config/wash_task.yaml'
                ),
            ),
            DeclareLaunchArgument('plan_only', default_value='true'),
            DeclareLaunchArgument('start_api', default_value='true'),
            DeclareLaunchArgument(
                'api_config_file',
                default_value=(
                    get_package_share_directory('washbot_api')
                    + '/config/api.yaml'
                ),
            ),
            Node(
                package='washbot_decision',
                executable='waypoint_manager',
                name='waypoint_manager',
                output='screen',
                parameters=[{'data_dir': data_dir}],
            ),
            Node(
                package='washbot_decision',
                executable='wash_patrol_executor',
                name='wash_patrol_executor',
                output='screen',
                parameters=[
                    {
                        'config_file': config_file,
                        'plan_only': plan_only,
                    }
                ],
            ),
            Node(
                package='washbot_decision',
                executable='task_manager',
                name='task_manager',
                output='screen',
                parameters=[{'skip_navigate_to_start': True}],
            ),
            Node(
                package='washbot_decision',
                executable='robot_state_aggregator',
                name='robot_state_aggregator',
                output='screen',
            ),
            Node(
                package='washbot_api',
                executable='washbot_api',
                name='washbot_api',
                output='screen',
                condition=IfCondition(start_api),
                arguments=['--config', api_config_file],
                respawn=True,
                respawn_delay=3.0,
            ),
        ]
    )
