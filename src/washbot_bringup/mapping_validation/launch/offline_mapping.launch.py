#!/usr/bin/env python3

"""Start the production-candidate mapping stack without hardware or motion."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Build a replay-only mapping launch description."""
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
    mapping_config = PathJoinSubstitution([
        FindPackageShare('washbot_bringup'),
        'config',
        'slam_toolbox_mapping.yaml',
    ])
    rviz_config = PathJoinSubstitution([
        FindPackageShare('washbot_bringup'),
        'mapping_validation',
        'rviz',
        'mapping_validation.rviz',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use rosbag /clock for deterministic replay.',
        ),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Load the isolated mapping RViz configuration.',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': Command(['xacro ', robot_model]),
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        ),
        Node(
            package='robot_localization', executable='ekf_node',
            name='ekf_filter_node',
            parameters=[ekf_config, {'use_sim_time': use_sim_time}],
            remappings=[('odometry/filtered', '/odom')],
            output='screen',
        ),
        Node(
            package='slam_toolbox', executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[mapping_config, {'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='mapping_validation_rviz',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz),
            output='screen',
        ),
    ])
