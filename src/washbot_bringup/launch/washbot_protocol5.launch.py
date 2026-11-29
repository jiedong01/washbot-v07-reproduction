#!/usr/bin/env python3
"""Start the Protocol 5 base, product layer, Nav2 and safety chain."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


TASK_ROLES = (
    'idle',
    'mapping',
    'navigation',
    'auto_navigation',
    'auto_work',
)


def _is_true(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def validate_protocol5_options(task_role, enable_final_output):
    if task_role not in TASK_ROLES:
        raise RuntimeError(
            'task_role must be ' + ', '.join(TASK_ROLES)
        )
    if enable_final_output and task_role == 'idle':
        raise RuntimeError(
            'enable_final_output=true requires a non-idle task_role'
        )


def build_protocol5_actions(
    base_parameters,
    motion_parameters,
    network_overrides,
    task_role,
    enable_final_output,
    require_imu,
    allow_unverified_camera,
):
    managed_nodes = ['velocity_smoother', 'collision_monitor']
    return [
        Node(
            package='washbot_base_driver',
            executable='base_driver_node',
            name='base_driver_node',
            output='screen',
            parameters=[base_parameters, network_overrides],
        ),
        Node(
            package='washbot_decision',
            executable='protocol5_task_coordinator',
            name='protocol5_task_coordinator',
            output='screen',
            parameters=[{
                'task_role': task_role,
                'require_imu': require_imu,
                'allow_unverified_camera': allow_unverified_camera,
            }],
        ),
        Node(
            package='washbot_bringup',
            executable='cmd_vel_arbiter',
            name='cmd_vel_arbiter',
            output='screen',
            parameters=[motion_parameters],
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[motion_parameters],
            remappings=[
                ('cmd_vel', '/cmd_vel_selected'),
                ('cmd_vel_smoothed', '/cmd_vel_smoothed'),
            ],
        ),
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[motion_parameters],
        ),
        Node(
            package='washbot_bringup',
            executable='motion_gate',
            name='motion_gate',
            output='screen',
            parameters=[
                motion_parameters,
                {'output_enabled': enable_final_output},
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='protocol5_motion_chain_lifecycle_manager',
            output='screen',
            parameters=[{
                'autostart': True,
                'bond_timeout': 4.0,
                'node_names': managed_nodes,
            }],
        ),
    ]


def build_product_layer_actions(
    waypoint_data_dir,
    skip_navigate_to_start,
    start_api,
    api_config_file,
):
    """Start the product-layer nodes in the existing decision package."""
    return [
        Node(
            package='washbot_decision',
            executable='task_manager',
            name='task_manager',
            output='screen',
            parameters=[{
                'skip_navigate_to_start': skip_navigate_to_start,
            }],
        ),
        Node(
            package='washbot_decision',
            executable='waypoint_manager',
            name='waypoint_manager',
            output='screen',
            parameters=[{
                'data_dir': waypoint_data_dir,
            }],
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
        ),
    ]


def build_navigation_include(bringup_share):
    """Reuse the existing Nav2 launch without starting a second P5 owner."""
    navigation_launch = os.path.join(
        bringup_share, 'launch', 'washbot_navigation.launch.py'
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(navigation_launch),
        launch_arguments={
            'protocol_profile': '5.0',
            'start_protocol5_task_coordinator': 'false',
            'start_nav2': LaunchConfiguration('start_nav2'),
            'autostart': LaunchConfiguration('autostart_nav2'),
        }.items(),
    )


def _launch_protocol5(context):
    task_role = LaunchConfiguration('task_role').perform(context)
    enable_final_output = _is_true(
        LaunchConfiguration('enable_final_output').perform(context)
    )
    validate_protocol5_options(task_role, enable_final_output)

    base_share = get_package_share_directory('washbot_base_driver')
    bringup_share = get_package_share_directory('washbot_bringup')
    base_parameters = os.path.join(
        base_share, 'config', 'base_driver_protocol5.yaml'
    )
    motion_parameters = os.path.join(
        bringup_share, 'config', 'motion_chain_protocol5.yaml'
    )
    network_overrides = {
        'local_ip': LaunchConfiguration('local_ip'),
        'mcu_ip': LaunchConfiguration('mcu_ip'),
        'mcu_port': ParameterValue(
            LaunchConfiguration('mcu_port'), value_type=int
        ),
        'local_port': ParameterValue(
            LaunchConfiguration('local_port'), value_type=int
        ),
        'verify_mcu_ip': ParameterValue(
            LaunchConfiguration('verify_mcu_ip'), value_type=bool
        ),
        'verify_mcu_port': ParameterValue(
            LaunchConfiguration('verify_mcu_port'), value_type=bool
        ),
    }
    actions = build_protocol5_actions(
        base_parameters,
        motion_parameters,
        network_overrides,
        task_role,
        enable_final_output,
        ParameterValue(LaunchConfiguration('require_imu'), value_type=bool),
        ParameterValue(
            LaunchConfiguration('allow_unverified_camera'), value_type=bool
        ),
    )
    actions.extend(build_product_layer_actions(
        LaunchConfiguration('waypoint_data_dir'),
        ParameterValue(
            LaunchConfiguration('skip_navigate_to_start'), value_type=bool
        ),
        ParameterValue(LaunchConfiguration('start_api'), value_type=bool),
        LaunchConfiguration('api_config_file'),
    ))
    actions.append(build_navigation_include(bringup_share))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('local_ip', default_value='192.168.10.2'),
        DeclareLaunchArgument('mcu_ip', default_value='192.168.10.5'),
        DeclareLaunchArgument('mcu_port', default_value='20001'),
        DeclareLaunchArgument('local_port', default_value='20001'),
        DeclareLaunchArgument('verify_mcu_ip', default_value='true'),
        DeclareLaunchArgument('verify_mcu_port', default_value='false'),
        DeclareLaunchArgument(
            'task_role',
            default_value='idle',
            description=(
                'P5 owner role: idle, mapping, navigation, '
                'auto_navigation or auto_work'
            ),
        ),
        DeclareLaunchArgument(
            'enable_final_output',
            default_value='false',
            description=(
                'Explicitly authorize motion_gate output after supervised '
                'base and emergency-stop preparation'
            ),
        ),
        DeclareLaunchArgument('require_imu', default_value='true'),
        DeclareLaunchArgument(
            'allow_unverified_camera', default_value='false'
        ),
        DeclareLaunchArgument(
            'waypoint_data_dir',
            default_value='/home/sunrise/washbot_data/waypoints',
            description='Persistent product-layer waypoint directory',
        ),
        DeclareLaunchArgument('start_api', default_value='true'),
        DeclareLaunchArgument(
            'api_config_file',
            default_value=(
                os.path.join(
                    get_package_share_directory('washbot_api'),
                    'config',
                    'api.yaml',
                )
            ),
        ),
        DeclareLaunchArgument(
            'skip_navigate_to_start',
            default_value='true',
            description='Start the first task lap without a WASH_START goto',
        ),
        DeclareLaunchArgument(
            'start_nav2',
            default_value='true',
            description='Start the existing Nav2 servers',
        ),
        DeclareLaunchArgument(
            'autostart_nav2',
            default_value='false',
            description='Activate Nav2 lifecycle nodes automatically',
        ),
        OpaqueFunction(function=_launch_protocol5),
    ])
