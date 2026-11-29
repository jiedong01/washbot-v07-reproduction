# Copyright 2026 WashBot contributors
# SPDX-License-Identifier: Apache-2.0

"""Isolated artificial-polygon planner demo (odom, no real motion by default)."""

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
    rviz_config = os.path.join(
        package_share, 'planner', 'rviz', 'washbot_planner.rviz'
    )

    scenario = LaunchConfiguration('scenario')
    frame_id = LaunchConfiguration('frame_id')
    wash_distance = LaunchConfiguration('wash_distance')
    waypoint_spacing = LaunchConfiguration('waypoint_spacing')
    corner_radius = LaunchConfiguration('corner_radius')
    corner_speed = LaunchConfiguration('corner_speed')
    path_direction = LaunchConfiguration('path_direction')
    publish_test_data = LaunchConfiguration('publish_test_data')
    start_adapter = LaunchConfiguration('start_adapter')
    execution_enabled = LaunchConfiguration('execution_enabled')
    start_rviz = LaunchConfiguration('start_rviz')

    arguments = [
        DeclareLaunchArgument('scenario', default_value='rectangle'),
        DeclareLaunchArgument('frame_id', default_value='odom'),
        DeclareLaunchArgument('wash_distance', default_value='0.6'),
        DeclareLaunchArgument('waypoint_spacing', default_value='0.1'),
        DeclareLaunchArgument('corner_radius', default_value='0.3'),
        DeclareLaunchArgument('corner_speed', default_value='0.1'),
        DeclareLaunchArgument('path_direction', default_value='clockwise'),
        DeclareLaunchArgument('publish_test_data', default_value='true'),
        DeclareLaunchArgument('start_adapter', default_value='true'),
        DeclareLaunchArgument('execution_enabled', default_value='false'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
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
                'waypoint_spacing': ParameterValue(
                    waypoint_spacing, value_type=float
                ),
                'corner_radius': ParameterValue(
                    corner_radius, value_type=float
                ),
                'corner_speed': ParameterValue(corner_speed, value_type=float),
                'path_direction': path_direction,
                'use_prescribed_start': False,
                'auto_export': True,
            },
        ],
    )
    test_publisher = Node(
        condition=IfCondition(publish_test_data),
        package='washbot_mapping',
        executable='test_vehicle_polygon_publisher',
        name='test_vehicle_polygon_publisher',
        output='screen',
        parameters=[{'scenario': scenario, 'frame_id': frame_id}],
    )
    adapter = Node(
        condition=IfCondition(start_adapter),
        package='washbot_mapping',
        executable='path_follower_adapter',
        name='washbot_path_follower_adapter',
        output='screen',
        parameters=[config, {'execution_enabled': execution_enabled}],
    )
    rviz = Node(
        condition=IfCondition(start_rviz),
        package='rviz2',
        executable='rviz2',
        name='washbot_planner_rviz',
        arguments=['-d', rviz_config],
        output='screen',
    )
    return LaunchDescription(
        arguments + [planner, test_publisher, adapter, rviz]
    )
