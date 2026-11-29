#!/usr/bin/env python3
"""Start an authorized zero-motion Protocol 4.4 maintenance bench."""

import ipaddress
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


FINAL_MOTION_CHAIN_READY = False
MAINTENANCE_COMMAND_TOPIC = "/protocol44/maintenance_bench/base_cmd"
SAFE_ISOLATION_METHODS = (
    "wheels_raised",
    "drive_disabled",
    "mechanically_disconnected",
)


def _is_true(value):
    return value.strip().lower() in ("1", "true", "yes", "on")


def validate_maintenance_bench_options(
    command_topic,
    local_ip,
    mcu_ip,
    local_port,
    mcu_port,
    hardware_authorized,
    mechanical_isolation_confirmed,
    supervision_confirmed,
    known_good_snapshot_confirmed,
    connect_upper_velocity_sources,
    enable_motion_gate_output,
    automate_maintenance_writes,
    software_power_control,
    isolation_method,
    recorder_output,
    campaign_id,
    hardware_id,
    lower_firmware_id,
    operator,
):
    """Reject unsafe, automated, or untraceable maintenance options."""
    if FINAL_MOTION_CHAIN_READY:
        raise RuntimeError("maintenance bench requires final readiness false")
    confirmations = {
        "hardware_authorized": hardware_authorized,
        "mechanical_isolation_confirmed": mechanical_isolation_confirmed,
        "supervision_confirmed": supervision_confirmed,
        "known_good_snapshot_confirmed": known_good_snapshot_confirmed,
    }
    for name, confirmed in confirmations.items():
        if not confirmed:
            raise RuntimeError(f"maintenance bench requires {name}:=true")
    if connect_upper_velocity_sources:
        raise RuntimeError("maintenance bench forbids upper velocity sources")
    if enable_motion_gate_output:
        raise RuntimeError("maintenance bench forbids motion gate output")
    if automate_maintenance_writes:
        raise RuntimeError("maintenance bench forbids automated writes")
    if software_power_control:
        raise RuntimeError("maintenance bench forbids software power control")
    if command_topic != MAINTENANCE_COMMAND_TOPIC:
        raise RuntimeError("maintenance command topic must remain isolated")
    try:
        local_address = ipaddress.ip_address(local_ip)
        mcu_address = ipaddress.ip_address(mcu_ip)
    except ValueError as error:
        raise RuntimeError("maintenance endpoints must be valid IP addresses") from error
    if any(
        address.version != 4
        or address.is_loopback
        or address.is_unspecified
        or address.is_multicast
        for address in (local_address, mcu_address)
    ):
        raise RuntimeError(
            "maintenance endpoints must be non-loopback unicast IPv4"
        )
    if not 1 <= local_port <= 65535 or not 1 <= mcu_port <= 65535:
        raise RuntimeError("maintenance UDP ports must be in [1, 65535]")
    if isolation_method not in SAFE_ISOLATION_METHODS:
        raise RuntimeError("maintenance isolation method is not physical")
    if not str(recorder_output).strip() or not os.path.isabs(recorder_output):
        raise RuntimeError("recorder_output must be an absolute path")
    identifiers = {
        "campaign_id": campaign_id,
        "hardware_id": hardware_id,
        "lower_firmware_id": lower_firmware_id,
        "operator": operator,
    }
    for name, value in identifiers.items():
        if not str(value).strip() or value in (
            "NOT_RECORDED",
            "LOCAL_FAKE",
            "LOCAL_TEST",
        ):
            raise RuntimeError(f"maintenance bench requires a real {name}")


def build_maintenance_bench_actions(
    base_parameters,
    motion_parameters,
    command_topic,
    local_ip,
    mcu_ip,
    local_port,
    mcu_port,
    recorder_output,
    isolation_method,
    campaign_id,
    hardware_id,
    lower_firmware_id,
    software_baseline,
    operator,
):
    """Build only the base, locked gate, and read-only audit recorder."""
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
        executable="protocol44_maintenance_recorder",
        name="protocol44_maintenance_recorder",
        output="screen",
        arguments=[
            "--output",
            recorder_output,
            "--campaign-id",
            campaign_id,
            "--real-hardware",
            "--supervised",
            "--isolation-method",
            isolation_method,
            "--hardware-id",
            hardware_id,
            "--lower-firmware-id",
            lower_firmware_id,
            "--software-baseline",
            software_baseline,
            "--operator",
            operator,
        ],
    )
    return [base_driver, motion_gate, recorder]


def _launch_maintenance_bench(context, base_parameters, motion_parameters):
    values = {
        name: LaunchConfiguration(name).perform(context)
        for name in (
            "maintenance_command_topic",
            "maintenance_local_ip",
            "maintenance_mcu_ip",
            "maintenance_local_port",
            "maintenance_mcu_port",
            "isolation_method",
            "recorder_output",
            "campaign_id",
            "hardware_id",
            "lower_firmware_id",
            "software_baseline",
            "operator",
        )
    }
    booleans = {
        name: _is_true(LaunchConfiguration(name).perform(context))
        for name in (
            "hardware_authorized",
            "mechanical_isolation_confirmed",
            "supervision_confirmed",
            "known_good_snapshot_confirmed",
            "connect_upper_velocity_sources",
            "enable_motion_gate_output",
            "automate_maintenance_writes",
            "software_power_control",
        )
    }
    validate_maintenance_bench_options(
        command_topic=values["maintenance_command_topic"],
        local_ip=values["maintenance_local_ip"],
        mcu_ip=values["maintenance_mcu_ip"],
        local_port=int(values["maintenance_local_port"]),
        mcu_port=int(values["maintenance_mcu_port"]),
        isolation_method=values["isolation_method"],
        recorder_output=values["recorder_output"],
        campaign_id=values["campaign_id"],
        hardware_id=values["hardware_id"],
        lower_firmware_id=values["lower_firmware_id"],
        operator=values["operator"],
        **booleans,
    )
    return build_maintenance_bench_actions(
        base_parameters,
        motion_parameters,
        values["maintenance_command_topic"],
        values["maintenance_local_ip"],
        values["maintenance_mcu_ip"],
        int(values["maintenance_local_port"]),
        int(values["maintenance_mcu_port"]),
        values["recorder_output"],
        values["isolation_method"],
        values["campaign_id"],
        values["hardware_id"],
        values["lower_firmware_id"],
        values["software_baseline"],
        values["operator"],
    )


def generate_launch_description():
    """Create the explicit physical-isolation maintenance bench."""
    base_share = get_package_share_directory("washbot_base_driver")
    bringup_share = get_package_share_directory("washbot_bringup")
    base_parameters = os.path.join(
        base_share, "config", "base_driver_protocol44.yaml"
    )
    motion_parameters = os.path.join(
        bringup_share, "config", "motion_chain_protocol44.yaml"
    )
    arguments = [
        DeclareLaunchArgument(
            "maintenance_command_topic",
            default_value=MAINTENANCE_COMMAND_TOPIC,
        ),
        DeclareLaunchArgument("maintenance_local_ip", default_value="192.168.10.2"),
        DeclareLaunchArgument("maintenance_mcu_ip", default_value="192.168.10.5"),
        DeclareLaunchArgument("maintenance_local_port", default_value="20001"),
        DeclareLaunchArgument("maintenance_mcu_port", default_value="20001"),
        DeclareLaunchArgument("hardware_authorized", default_value="false"),
        DeclareLaunchArgument(
            "mechanical_isolation_confirmed", default_value="false"
        ),
        DeclareLaunchArgument("supervision_confirmed", default_value="false"),
        DeclareLaunchArgument(
            "known_good_snapshot_confirmed", default_value="false"
        ),
        DeclareLaunchArgument("isolation_method", default_value="wheels_raised"),
        DeclareLaunchArgument("campaign_id", default_value="NOT_RECORDED"),
        DeclareLaunchArgument("hardware_id", default_value="NOT_RECORDED"),
        DeclareLaunchArgument(
            "lower_firmware_id", default_value="NOT_RECORDED"
        ),
        DeclareLaunchArgument("software_baseline", default_value="local-worktree"),
        DeclareLaunchArgument("operator", default_value="NOT_RECORDED"),
        DeclareLaunchArgument(
            "recorder_output",
            default_value="/tmp/protocol44_step43_maintenance_record.json",
        ),
        DeclareLaunchArgument(
            "connect_upper_velocity_sources", default_value="false"
        ),
        DeclareLaunchArgument("enable_motion_gate_output", default_value="false"),
        DeclareLaunchArgument("automate_maintenance_writes", default_value="false"),
        DeclareLaunchArgument("software_power_control", default_value="false"),
    ]
    return LaunchDescription(
        arguments
        + [
            OpaqueFunction(
                function=_launch_maintenance_bench,
                args=[base_parameters, motion_parameters],
            )
        ]
    )
