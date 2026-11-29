# Copyright 2026 WashBot contributors
# SPDX-License-Identifier: Apache-2.0

"""Real-robot map-frame planner follow: envelope polygon -> Path -> FollowPath.

Does not unlock FINAL_MOTION_CHAIN. execution_enabled defaults false.
Requires external Nav2 + map localization when following for real.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory('washbot_mapping')
    config = os.path.join(package_share, 'planner', 'config', 'planner.yaml')

    frame_id = LaunchConfiguration('frame_id')
    wash_distance = LaunchConfiguration('wash_distance')
    execution_enabled = LaunchConfiguration('execution_enabled')
    use_prescribed_start = LaunchConfiguration('use_prescribed_start')
    start_x = LaunchConfiguration('start_x')
    start_y = LaunchConfiguration('start_y')
    use_envelope = LaunchConfiguration('use_envelope')
    start_adapter = LaunchConfiguration('start_adapter')
    snapshot_file = LaunchConfiguration('snapshot_file')

    arguments = [
        DeclareLaunchArgument('frame_id', default_value='map'),
        DeclareLaunchArgument('wash_distance', default_value='0.6'),
        DeclareLaunchArgument('execution_enabled', default_value='false'),
        DeclareLaunchArgument('use_prescribed_start', default_value='true'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('use_envelope', default_value='true'),
        DeclareLaunchArgument('start_adapter', default_value='true'),
        DeclareLaunchArgument(
            'snapshot_file',
            default_value='',
            description='Offline 48.3 *_wheel_stops.yaml/JSON for envelope',
        ),
    ]

    planner = Node(
        package='washbot_mapping',
        executable='planner_node',
        name='washbot_planner',
        output='screen',
        parameters=[
            config,
            {
                'frame_id': frame_id,
                'wash_distance': ParameterValue(
                    wash_distance, value_type=float
                ),
                'use_prescribed_start': use_prescribed_start,
                'start_x': ParameterValue(start_x, value_type=float),
                'start_y': ParameterValue(start_y, value_type=float),
                'auto_export': True,
                'export_directory': '~/ros2_ws/maps/mapping',
            },
        ],
    )
    envelope = Node(
        condition=IfCondition(use_envelope),
        package='washbot_mapping',
        executable='envelope_polygon_publisher',
        name='envelope_polygon_publisher',
        output='screen',
        parameters=[
            {
                'frame_id': frame_id,
                'snapshot_file': snapshot_file,
            },
        ],
    )
    adapter = Node(
        condition=IfCondition(start_adapter),
        package='washbot_mapping',
        executable='path_follower_adapter',
        name='washbot_path_follower_adapter',
        output='screen',
        parameters=[config, {'execution_enabled': execution_enabled}],
    )
    return LaunchDescription(arguments + [planner, envelope, adapter])
