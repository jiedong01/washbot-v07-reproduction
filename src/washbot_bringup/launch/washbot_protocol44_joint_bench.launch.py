#!/usr/bin/env python3
"""Start the explicitly authorized, zero-motion Protocol 4.4 joint bench."""

import ipaddress
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


FINAL_MOTION_CHAIN_READY = False
JOINT_BENCH_COMMAND_TOPIC = "/protocol44/joint_bench/base_cmd"
SAFE_ISOLATION_METHODS = (
    "wheels_raised",
    "drive_disabled",
    "mechanically_disconnected",
)


def _is_true(value):
    return value.strip().lower() in ("1", "true", "yes", "on")


def validate_joint_bench_options(
    command_topic,
    local_ip,
    mcu_ip,
    local_port,
    mcu_port,
    hardware_authorized,
    mechanical_isolation_confirmed,
    connect_upper_velocity_sources,
    enable_motion_gate_output,
    isolation_method,
    recorder_output,
):
    """Reject unsafe or incomplete joint-bench launch options."""
    if FINAL_MOTION_CHAIN_READY:
        raise RuntimeError("joint bench requires final readiness false")
    if not hardware_authorized:
        raise RuntimeError(
            "joint bench requires hardware_authorized:=true"
        )
    if not mechanical_isolation_confirmed:
        raise RuntimeError(
            "joint bench requires mechanical_isolation_confirmed:=true"
        )
    if connect_upper_velocity_sources:
        raise RuntimeError("joint bench forbids upper velocity sources")
    if enable_motion_gate_output:
        raise RuntimeError("joint bench forbids motion gate output")
    if command_topic != JOINT_BENCH_COMMAND_TOPIC:
        raise RuntimeError(
            "joint bench command topic must remain isolated"
        )
    try:
        local_address = ipaddress.ip_address(local_ip)
        mcu_address = ipaddress.ip_address(mcu_ip)
    except ValueError as error:
        raise RuntimeError("joint bench endpoints must be valid IP addresses") from error
    if (
        local_address.version != 4
        or mcu_address.version != 4
        or local_address.is_loopback
        or mcu_address.is_loopback
        or local_address.is_unspecified
        or mcu_address.is_unspecified
        or local_address.is_multicast
        or mcu_address.is_multicast
    ):
        raise RuntimeError("joint bench endpoints must be non-loopback unicast IPv4")
    if not 1 <= local_port <= 65535 or not 1 <= mcu_port <= 65535:
        raise RuntimeError("joint bench UDP ports must be in [1, 65535]")
    if isolation_method not in SAFE_ISOLATION_METHODS:
        raise RuntimeError("joint bench isolation method is not physical and safe")
    if not str(recorder_output).strip() or not os.path.isabs(recorder_output):
        raise RuntimeError("recorder_output must be an absolute path")


def build_joint_bench_actions(
    base_parameters,
    motion_parameters,
    command_topic,
    local_ip,
    mcu_ip,
    local_port,
    mcu_port,
    recorder_output,
    isolation_method,
    hardware_id,
    lower_firmware_id,
    software_baseline,
):
    """Build only base, locked gate, and the read-only recorder."""
    base_driver = Node(
        package="washbot_base_driver",
        executable="base_driver_node",
        name="base_driver_node",
        output="screen",
        parameters=[
            base_parameters,
            {
                "protocol_version": "4.4",
                "transport": "udp",
                "local_ip": local_ip,
                "mcu_ip": mcu_ip,
                "local_port": local_port,
                "mcu_port": mcu_port,
                "verify_mcu_ip": True,
                "verify_mcu_port": True,
                "cmd_topic": command_topic,
                "publish_tf": False,
                "command_send_rate": 50.0,
                "cmd_timeout_ms": 100,
                "valid_ms": 100,
            },
        ],
    )
    motion_gate = Node(
        package="washbot_bringup",
        executable="motion_gate",
        name="motion_gate",
        output="screen",
        parameters=[motion_parameters, {"output_enabled": False}],
    )
    recorder = Node(
        package="washbot_base_driver",
        executable="protocol44_bench_recorder",
        name="protocol44_bench_recorder",
        output="screen",
        arguments=[
            "--output",
            recorder_output,
            "--real-hardware",
            "--isolation-method",
            isolation_method,
            "--hardware-id",
            hardware_id,
            "--lower-firmware-id",
            lower_firmware_id,
            "--software-baseline",
            software_baseline,
        ],
    )
    return [base_driver, motion_gate, recorder]


def _launch_joint_bench(context, base_parameters, motion_parameters):
    command_topic = LaunchConfiguration("joint_bench_command_topic").perform(
        context
    )
    local_ip = LaunchConfiguration("joint_bench_local_ip").perform(context)
    mcu_ip = LaunchConfiguration("joint_bench_mcu_ip").perform(context)
    local_port = int(
        LaunchConfiguration("joint_bench_local_port").perform(context)
    )
    mcu_port = int(
        LaunchConfiguration("joint_bench_mcu_port").perform(context)
    )
    hardware_authorized = _is_true(
        LaunchConfiguration("hardware_authorized").perform(context)
    )
    isolation_confirmed = _is_true(
        LaunchConfiguration("mechanical_isolation_confirmed").perform(context)
    )
    connect_upper = _is_true(
        LaunchConfiguration("connect_upper_velocity_sources").perform(context)
    )
    enable_output = _is_true(
        LaunchConfiguration("enable_motion_gate_output").perform(context)
    )
    isolation_method = LaunchConfiguration("isolation_method").perform(context)
    recorder_output = LaunchConfiguration("recorder_output").perform(context)
    hardware_id = LaunchConfiguration("hardware_id").perform(context)
    lower_firmware_id = LaunchConfiguration("lower_firmware_id").perform(context)
    software_baseline = LaunchConfiguration("software_baseline").perform(context)
    validate_joint_bench_options(
        command_topic,
        local_ip,
        mcu_ip,
        local_port,
        mcu_port,
        hardware_authorized,
        isolation_confirmed,
        connect_upper,
        enable_output,
        isolation_method,
        recorder_output,
    )
    return build_joint_bench_actions(
        base_parameters,
        motion_parameters,
        command_topic,
        local_ip,
        mcu_ip,
        local_port,
        mcu_port,
        recorder_output,
        isolation_method,
        hardware_id,
        lower_firmware_id,
        software_baseline,
    )


def generate_launch_description():
    """Create the explicit physical-isolation Protocol 4.4 bench."""
    base_share = get_package_share_directory("washbot_base_driver")
    bringup_share = get_package_share_directory("washbot_bringup")
    base_parameters = os.path.join(
        base_share, "config", "base_driver_protocol44.yaml"
    )
    motion_parameters = os.path.join(
        bringup_share, "config", "motion_chain_protocol44.yaml"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "joint_bench_command_topic",
                default_value=JOINT_BENCH_COMMAND_TOPIC,
            ),
            DeclareLaunchArgument("joint_bench_local_ip", default_value="192.168.10.2"),
            DeclareLaunchArgument("joint_bench_mcu_ip", default_value="192.168.10.5"),
            DeclareLaunchArgument("joint_bench_local_port", default_value="20001"),
            DeclareLaunchArgument("joint_bench_mcu_port", default_value="20001"),
            DeclareLaunchArgument("hardware_authorized", default_value="false"),
            DeclareLaunchArgument(
                "mechanical_isolation_confirmed", default_value="false"
            ),
            DeclareLaunchArgument("isolation_method", default_value="wheels_raised"),
            DeclareLaunchArgument("hardware_id", default_value="NOT_RECORDED"),
            DeclareLaunchArgument(
                "lower_firmware_id", default_value="NOT_RECORDED"
            ),
            DeclareLaunchArgument(
                "software_baseline", default_value="local-worktree"
            ),
            DeclareLaunchArgument(
                "recorder_output",
                default_value="/tmp/protocol44_step41_bench_record.json",
            ),
            DeclareLaunchArgument(
                "connect_upper_velocity_sources", default_value="false"
            ),
            DeclareLaunchArgument("enable_motion_gate_output", default_value="false"),
            OpaqueFunction(
                function=_launch_joint_bench,
                args=[base_parameters, motion_parameters],
            ),
        ]
    )
