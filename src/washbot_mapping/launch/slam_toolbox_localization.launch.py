import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _validate_posegraph(context):
    base_path = LaunchConfiguration('posegraph_path').perform(context).strip()
    if not base_path:
        raise RuntimeError(
            'start_localization=true requires posegraph_path. Provide the '
            'base path shared by <path>.posegraph and <path>.data.'
        )
    if base_path.endswith(('.posegraph', '.data')):
        raise RuntimeError(
            'posegraph_path must be a base path without .posegraph or .data.'
        )

    missing = [
        candidate
        for candidate in (base_path + '.posegraph', base_path + '.data')
        if not os.path.isfile(candidate)
    ]
    if missing:
        raise RuntimeError(
            'SLAM Toolbox localization requires both posegraph files. '
            'Missing: ' + ', '.join(missing)
        )
    return []


def generate_launch_description():
    mapping_share = get_package_share_directory('washbot_mapping')
    use_sim_time = LaunchConfiguration('use_sim_time')
    posegraph_path = LaunchConfiguration('posegraph_path')
    localization_params = os.path.join(
        mapping_share, 'config', 'slam_toolbox_localization.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the ROS simulation clock',
        ),
        DeclareLaunchArgument(
            'posegraph_path',
            default_value='',
            description=(
                'Base path shared by the required .posegraph and .data files'
            ),
        ),
        OpaqueFunction(function=_validate_posegraph),
        Node(
            package='slam_toolbox',
            executable='localization_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                localization_params,
                {
                    'use_sim_time': use_sim_time,
                    'map_file_name': posegraph_path,
                },
            ],
        ),
    ])
