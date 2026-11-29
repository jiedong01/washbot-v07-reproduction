#!/usr/bin/env python3

"""Start only the dedicated mapping RViz configuration."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Build the RViz-only launch description."""
    config = PathJoinSubstitution([
        FindPackageShare('washbot_bringup'),
        'mapping_validation',
        'rviz',
        'mapping_validation.rviz',
    ])
    return LaunchDescription([
        Node(
            package='rviz2', executable='rviz2',
            name='mapping_validation_rviz', arguments=['-d', config],
            output='screen',
        ),
    ])
