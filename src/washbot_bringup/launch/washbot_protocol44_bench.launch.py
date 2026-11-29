#!/usr/bin/env python3
"""Start a localhost-only Protocol 4.4 zero-motion bench."""

import ipaddress
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


FINAL_MOTION_CHAIN_READY = False
DEFAULT_BENCH_COMMAND_TOPIC = '/protocol44/bench/base_cmd'


def _is_true(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def validate_protocol44_bench_options(
    command_topic,
    local_ip,
    mcu_ip,
    local_port,
    mcu_port,
    connect_upper_velocity_sources,
    enable_motion_gate_output,
):
    """Reject any option that could connect the bench to a motion source."""
    if FINAL_MOTION_CHAIN_READY:
        raise RuntimeError('Protocol 4.4 bench requires final readiness false')
    if connect_upper_velocity_sources:
        raise RuntimeError('Protocol 4.4 bench forbids upper velocity sources')
    if enable_motion_gate_output:
        raise RuntimeError('Protocol 4.4 bench forbids motion gate output')
    if not command_topic.startswith('/protocol44/bench/'):
        raise RuntimeError(
            'bench_command_topic must use the /protocol44/bench/ namespace'
        )
    if not ipaddress.ip_address(local_ip).is_loopback:
        raise RuntimeError('bench_local_ip must be loopback')
    if not ipaddress.ip_address(mcu_ip).is_loopback:
        raise RuntimeError('bench_mcu_ip must be loopback')
    if not 1 <= local_port <= 65535 or not 1 <= mcu_port <= 65535:
        raise RuntimeError('bench UDP ports must be in [1, 65535]')
    if local_port == mcu_port:
        raise RuntimeError('localhost bench UDP ports must be distinct')


def build_protocol44_bench_actions(
    base_parameters,
    motion_parameters,
    command_topic,
    local_ip,
    mcu_ip,
    local_port,
    mcu_port,
):
    """Build the base and locked gate without upstream command publishers."""
    base_driver = Node(
        package='washbot_base_driver',
        executable='base_driver_node',
        name='base_driver_node',
        output='screen',
        parameters=[
            base_parameters,
            {
                'protocol_version': '4.4',
                'transport': 'udp',
                'local_ip': local_ip,
                'mcu_ip': mcu_ip,
                'local_port': local_port,
                'mcu_port': mcu_port,
                'verify_mcu_ip': True,
                'verify_mcu_port': True,
                'cmd_topic': command_topic,
                'publish_tf': False,
                'command_send_rate': 50.0,
                'cmd_timeout_ms': 100,
                'valid_ms': 100,
            },
        ],
    )
    motion_gate = Node(
        package='washbot_bringup',
        executable='motion_gate',
        name='motion_gate',
        output='screen',
        parameters=[motion_parameters, {'output_enabled': False}],
    )
    return [base_driver, motion_gate]


def _launch_protocol44_bench(context, base_parameters, motion_parameters):
    """Resolve and validate all user-visible arguments before node startup."""
    command_topic = LaunchConfiguration('bench_command_topic').perform(
        context
    )
    local_ip = LaunchConfiguration('bench_local_ip').perform(context)
    mcu_ip = LaunchConfiguration('bench_mcu_ip').perform(context)
    local_port = int(
        LaunchConfiguration('bench_local_port').perform(context)
    )
    mcu_port = int(LaunchConfiguration('bench_mcu_port').perform(context))
    connect_upper = _is_true(
        LaunchConfiguration('connect_upper_velocity_sources').perform(context)
    )
    enable_output = _is_true(
        LaunchConfiguration('enable_motion_gate_output').perform(context)
    )
    validate_protocol44_bench_options(
        command_topic,
        local_ip,
        mcu_ip,
        local_port,
        mcu_port,
        connect_upper,
        enable_output,
    )
    return build_protocol44_bench_actions(
        base_parameters,
        motion_parameters,
        command_topic,
        local_ip,
        mcu_ip,
        local_port,
        mcu_port,
    )


def generate_launch_description():
    """Create the installed localhost Protocol 4.4 bench launch."""
    base_share = get_package_share_directory('washbot_base_driver')
    bringup_share = get_package_share_directory('washbot_bringup')
    base_parameters = os.path.join(
        base_share, 'config', 'base_driver_protocol44.yaml'
    )
    motion_parameters = os.path.join(
        bringup_share, 'config', 'motion_chain_protocol44.yaml'
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'bench_command_topic',
            default_value=DEFAULT_BENCH_COMMAND_TOPIC,
            description='Isolated base command topic with no publisher',
        ),
        DeclareLaunchArgument(
            'bench_local_ip',
            default_value='127.0.0.1',
            description='Loopback-only host endpoint',
        ),
        DeclareLaunchArgument(
            'bench_mcu_ip',
            default_value='127.0.0.1',
            description='Loopback-only fake lower endpoint',
        ),
        DeclareLaunchArgument('bench_local_port', default_value='25445'),
        DeclareLaunchArgument('bench_mcu_port', default_value='25444'),
        DeclareLaunchArgument(
            'connect_upper_velocity_sources',
            default_value='false',
            description='Must remain false for this bench launch',
        ),
        DeclareLaunchArgument(
            'enable_motion_gate_output',
            default_value='false',
            description='Must remain false for this bench launch',
        ),
        OpaqueFunction(
            function=_launch_protocol44_bench,
            args=[base_parameters, motion_parameters],
        ),
    ])
