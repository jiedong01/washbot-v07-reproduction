#!/usr/bin/env python3
# Copyright 2026 WashBot Project Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Start the Stage D software motion chain without a real base connection."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


FINAL_MOTION_CHAIN_READY = False
MOTION_CONFIGURATION_FILES = {
    'development': 'motion_chain.yaml',
    'protocol44': 'motion_chain_protocol44.yaml',
    'protocol5': 'motion_chain_protocol5.yaml',
}


def _is_true(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def validate_stage_d_options(connect_base_driver):
    """Keep the real base and final readiness locked during Stage D."""
    if connect_base_driver:
        raise RuntimeError('Stage D forbids connecting base_driver')
    if FINAL_MOTION_CHAIN_READY:
        raise RuntimeError(
            'Stage D requires FINAL_MOTION_CHAIN_READY to remain false.'
        )


def resolve_motion_configuration(share, configuration):
    """Resolve only installed, versioned motion-chain configurations."""
    if configuration not in MOTION_CONFIGURATION_FILES:
        raise RuntimeError(
            'configuration must be development, protocol44 or protocol5'
        )
    return os.path.join(
        share, 'config', MOTION_CONFIGURATION_FILES[configuration]
    )


def build_stage_d_actions(
    parameters,
    start_arbiter,
    start_velocity_smoother,
    start_collision_monitor,
    start_motion_gate,
):
    """Build only the requested isolated software-chain actions."""
    actions = []
    managed_nodes = []

    if start_arbiter:
        actions.append(Node(
            package='washbot_bringup',
            executable='cmd_vel_arbiter',
            name='cmd_vel_arbiter',
            output='screen',
            parameters=[parameters],
        ))
    if start_velocity_smoother:
        actions.append(Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[parameters],
            remappings=[
                ('cmd_vel', '/cmd_vel_selected'),
                ('cmd_vel_smoothed', '/cmd_vel_smoothed'),
            ],
        ))
        managed_nodes.append('velocity_smoother')
    if start_collision_monitor:
        actions.append(Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[parameters],
        ))
        managed_nodes.append('collision_monitor')
    if start_motion_gate:
        actions.append(Node(
            package='washbot_bringup',
            executable='motion_gate',
            name='motion_gate',
            output='screen',
            parameters=[parameters, {'output_enabled': False}],
        ))
    if managed_nodes:
        actions.append(Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='motion_chain_lifecycle_manager',
            output='screen',
            parameters=[{
                'autostart': True,
                'bond_timeout': 4.0,
                'node_names': managed_nodes,
            }],
        ))
    return actions


def _launch_stage_d_actions(context, share):
    """Resolve launch arguments before creating any process action."""
    validate_stage_d_options(
        _is_true(LaunchConfiguration('connect_base_driver').perform(context))
    )
    parameters = resolve_motion_configuration(
        share, LaunchConfiguration('configuration').perform(context)
    )
    return build_stage_d_actions(
        parameters,
        _is_true(LaunchConfiguration('start_arbiter').perform(context)),
        _is_true(
            LaunchConfiguration('start_velocity_smoother').perform(context)
        ),
        _is_true(
            LaunchConfiguration('start_collision_monitor').perform(context)
        ),
        _is_true(LaunchConfiguration('start_motion_gate').perform(context)),
    )


def generate_launch_description():
    """Create the isolated Stage D motion-chain launch."""
    share = get_package_share_directory('washbot_bringup')

    return LaunchDescription([
        DeclareLaunchArgument(
            'configuration',
            default_value='development',
            description=(
                'Versioned config: development, protocol44 or protocol5'
            ),
        ),
        DeclareLaunchArgument(
            'start_arbiter',
            default_value='true',
            description='Start cmd_vel_arbiter in the isolated chain',
        ),
        DeclareLaunchArgument(
            'start_velocity_smoother',
            default_value='true',
            description='Start the isolated Nav2 velocity smoother',
        ),
        DeclareLaunchArgument(
            'start_collision_monitor',
            default_value='true',
            description='Start the isolated Nav2 collision monitor',
        ),
        DeclareLaunchArgument(
            'start_motion_gate',
            default_value='true',
            description='Start motion_gate with final output deployment-locked',
        ),
        DeclareLaunchArgument(
            'connect_base_driver',
            default_value='false',
            description='Real base connection is forbidden in Stage D',
        ),
        OpaqueFunction(
            function=_launch_stage_d_actions,
            args=[share],
        ),
    ])
