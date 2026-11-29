#!/usr/bin/env python3

"""Load a raster map in isolation; this launch is not a localizer."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _validate_map(context):
    path = Path(LaunchConfiguration('map').perform(context)).expanduser()
    if not path.is_file() or path.suffix not in ('.yaml', '.yml'):
        raise RuntimeError('map must name an existing YAML file')
    return []


def generate_launch_description():
    """Build a map-server-only validation launch description."""
    map_path = LaunchConfiguration('map')
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz_config = PathJoinSubstitution([
        FindPackageShare('washbot_bringup'),
        'mapping_validation',
        'rviz',
        'mapping_validation.rviz',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_validate_map),
        Node(
            package='nav2_map_server', executable='map_server',
            name='mapping_validation_map_server', output='screen',
            parameters=[{
                'yaml_filename': map_path,
                'use_sim_time': use_sim_time,
            }],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='mapping_validation_map_lifecycle', output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['mapping_validation_map_server'],
                'use_sim_time': use_sim_time,
            }],
        ),
        Node(
            package='rviz2', executable='rviz2',
            name='mapping_validation_rviz',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz), output='screen',
        ),
    ])
