#!/usr/bin/env python3

"""Load a SLAM Toolbox pose graph without hardware or active Nav2 motion."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _validate_posegraph(context):
    base = LaunchConfiguration('posegraph_path').perform(context).strip()
    if not base or base.endswith(('.posegraph', '.data')):
        raise RuntimeError(
            'posegraph_path must be a base path without an extension'
        )
    missing = [
        str(Path(base + suffix))
        for suffix in ('.posegraph', '.data')
        if not Path(base + suffix).is_file()
    ]
    if missing:
        raise RuntimeError('missing pose graph files: ' + ', '.join(missing))
    return []


def generate_launch_description():
    """Build a replay-only localization launch description."""
    posegraph = LaunchConfiguration('posegraph_path')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    robot_model = PathJoinSubstitution([
        FindPackageShare('washbot_description'),
        'urdf',
        'washbot_navigation.urdf.xacro',
    ])
    ekf_config = PathJoinSubstitution([
        FindPackageShare('washbot_bringup'),
        'config',
        'ekf_localization.yaml',
    ])
    localization_config = PathJoinSubstitution([
        FindPackageShare('washbot_bringup'),
        'config',
        'slam_toolbox_localization.yaml',
    ])
    rviz_config = PathJoinSubstitution([
        FindPackageShare('washbot_bringup'),
        'mapping_validation',
        'rviz',
        'mapping_validation.rviz',
    ])

    return LaunchDescription([
        DeclareLaunchArgument('posegraph_path'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_validate_posegraph),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': Command(['xacro ', robot_model]),
                'use_sim_time': use_sim_time,
            }], output='screen',
        ),
        Node(
            package='robot_localization', executable='ekf_node',
            name='ekf_filter_node',
            parameters=[ekf_config, {'use_sim_time': use_sim_time}],
            remappings=[('odometry/filtered', '/odom')],
            output='screen',
        ),
        Node(
            package='slam_toolbox',
            executable='localization_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[
                localization_config,
                {'map_file_name': posegraph, 'use_sim_time': use_sim_time},
            ], output='screen',
        ),
        Node(
            package='rviz2', executable='rviz2',
            name='mapping_validation_rviz',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz), output='screen',
        ),
    ])
