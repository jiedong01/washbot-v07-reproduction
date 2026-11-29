"""Launch only the isolated PolygonStamped TF adapter and optional RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('washbot_sight')
    config = os.path.join(share, 'config', 'polygon_tf.yaml')
    rviz_config = os.path.join(share, 'rviz', 'perception_integration.rviz')

    input_topic = LaunchConfiguration('input_topic')
    output_topic = LaunchConfiguration('output_topic')
    target_frame = LaunchConfiguration('target_frame')
    tf_timeout_sec = LaunchConfiguration('tf_timeout_sec')
    allow_latest = LaunchConfiguration('allow_latest_tf_fallback')
    project_to_ground = LaunchConfiguration('project_to_ground')
    ground_z = LaunchConfiguration('ground_z')
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_rviz = LaunchConfiguration('start_rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'input_topic', default_value='/washbot/perception/vehicle_polygon'),
        DeclareLaunchArgument(
            'output_topic',
            default_value='/washbot/perception/vehicle_polygon_transformed'),
        DeclareLaunchArgument('target_frame', default_value='odom'),
        DeclareLaunchArgument('tf_timeout_sec', default_value='0.2'),
        DeclareLaunchArgument(
            'allow_latest_tf_fallback', default_value='false'),
        DeclareLaunchArgument('project_to_ground', default_value='false'),
        DeclareLaunchArgument('ground_z', default_value='0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        Node(
            package='washbot_sight',
            executable='polygon_tf_node',
            name='polygon_tf_node',
            output='screen',
            parameters=[
                config,
                {
                    'input_topic': input_topic,
                    'output_topic': output_topic,
                    'target_frame': target_frame,
                    'tf_timeout_sec': ParameterValue(
                        tf_timeout_sec, value_type=float),
                    'allow_latest_tf_fallback': ParameterValue(
                        allow_latest, value_type=bool),
                    'project_to_ground': ParameterValue(
                        project_to_ground, value_type=bool),
                    'ground_z': ParameterValue(ground_z, value_type=float),
                    'use_sim_time': ParameterValue(
                        use_sim_time, value_type=bool),
                },
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='perception_integration_rviz',
            arguments=['-d', rviz_config],
            parameters=[{
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            }],
            condition=IfCondition(start_rviz),
            output='screen',
        ),
    ])
