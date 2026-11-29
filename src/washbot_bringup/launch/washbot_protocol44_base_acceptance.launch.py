#!/usr/bin/env python3
"""Start the explicitly authorized Protocol 4.4 base-only acceptance chain."""

import hashlib
import ipaddress
import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


FINAL_MOTION_CHAIN_READY = False
NAV2_AUTOSTART = False
FINAL_COMMAND_TOPIC = "/cmd_vel_final"
CONTROLLED_INPUT_TOPIC = "/protocol44/base_acceptance/teleop"
ALLOWED_PHASES = ("wheels_raised", "low_speed_dry", "low_speed_wet")
PREREQUISITE_SCHEMAS = {
    "step41": "washbot.protocol44.step41-acceptance-check.v1",
    "step42": "washbot.protocol44.step42-acceptance-check.v1",
    "step43": "washbot.protocol44.step43-acceptance-check.v1",
}


def _is_true(value):
    return value.strip().lower() in ("1", "true", "yes", "on")


def _content_hash(value):
    payload = dict(value)
    payload.pop("content_sha256", None)
    encoded = json.dumps(
        payload, sort_keys=True, separators=(",", ":")
    ).encode()
    return hashlib.sha256(encoded).hexdigest()


def validate_prerequisite_acceptance(name, raw_path):
    """Require one hash-protected real acceptance report from step 4.1-4.3."""
    path = os.path.abspath(os.path.expanduser(str(raw_path)))
    if not os.path.isabs(str(raw_path)) or not os.path.isfile(path):
        raise RuntimeError(
            f"{name}_acceptance must be an existing absolute file"
        )
    try:
        with open(path, "r", encoding="utf-8") as stream:
            value = json.load(stream)
    except (OSError, ValueError) as error:
        raise RuntimeError(
            f"cannot read {name}_acceptance: {error}"
        ) from error
    if not isinstance(value, dict):
        raise RuntimeError(f"{name}_acceptance must contain a JSON object")
    if value.get("schema") != PREREQUISITE_SCHEMAS[name]:
        raise RuntimeError(f"{name}_acceptance schema mismatch")
    if value.get("result") != "PASS" or value.get("real_hardware") is not True:
        raise RuntimeError(f"{name}_acceptance is not a real PASS")
    if value.get("content_sha256") != _content_hash(value):
        raise RuntimeError(f"{name}_acceptance content hash mismatch")
    if value.get("failures") != []:
        raise RuntimeError(f"{name}_acceptance contains failures")
    if name == "step42" and value.get("real_motion") is not True:
        raise RuntimeError(
            "step42_acceptance must contain real motion evidence"
        )
    if name == "step43" and value.get("real_power_cycle") is not True:
        raise RuntimeError("step43_acceptance must contain a real power cycle")
    return path


def validate_base_acceptance_options(
    *,
    local_ip,
    mcu_ip,
    local_port,
    mcu_port,
    hardware_authorized,
    real_motion_authorized,
    supervision_confirmed,
    physical_estop_confirmed,
    isolated_test_area_confirmed,
    lower_firmware_frozen,
    safety_signoff_confirmed,
    enable_motion_gate_output,
    connect_navigation,
    final_command_topic,
    controlled_input_topic,
    acceptance_phase,
    recorder_output,
    campaign_id,
    hardware_id,
    lower_firmware_id,
    software_baseline,
    operator,
    step41_acceptance,
    step42_acceptance,
    step43_acceptance,
):
    """Reject an incomplete or broader-than-base acceptance configuration."""
    if FINAL_MOTION_CHAIN_READY or NAV2_AUTOSTART:
        raise RuntimeError(
            "base acceptance requires navigation locks to remain false"
        )
    confirmations = {
        "hardware_authorized": hardware_authorized,
        "real_motion_authorized": real_motion_authorized,
        "supervision_confirmed": supervision_confirmed,
        "physical_estop_confirmed": physical_estop_confirmed,
        "isolated_test_area_confirmed": isolated_test_area_confirmed,
        "lower_firmware_frozen": lower_firmware_frozen,
        "safety_signoff_confirmed": safety_signoff_confirmed,
    }
    missing = [name for name, enabled in confirmations.items() if not enabled]
    if missing:
        raise RuntimeError(
            "base acceptance requires explicit confirmations: "
            + ", ".join(missing)
        )
    if not enable_motion_gate_output:
        raise RuntimeError(
            "base acceptance requires explicit gate output enable"
        )
    if connect_navigation:
        raise RuntimeError(
            "base acceptance forbids Nav2 and navigation sources"
        )
    if final_command_topic != FINAL_COMMAND_TOPIC:
        raise RuntimeError(
            "base acceptance final topic must be /cmd_vel_final"
        )
    if controlled_input_topic != CONTROLLED_INPUT_TOPIC:
        raise RuntimeError(
            "base acceptance input topic is fixed and isolated"
        )
    if acceptance_phase not in ALLOWED_PHASES:
        raise RuntimeError("base acceptance phase is not approved")
    for name, value in (
        ("campaign_id", campaign_id),
        ("hardware_id", hardware_id),
        ("lower_firmware_id", lower_firmware_id),
        ("software_baseline", software_baseline),
        ("operator", operator),
    ):
        if not str(value).strip() or str(value).startswith("NOT_"):
            raise RuntimeError(f"{name} must be recorded")
    if not os.path.isabs(recorder_output):
        raise RuntimeError("recorder_output must be an absolute path")
    try:
        local_address = ipaddress.ip_address(local_ip)
        mcu_address = ipaddress.ip_address(mcu_ip)
    except ValueError as error:
        raise RuntimeError(
            "base acceptance endpoints must be valid IPs"
        ) from error
    for address in (local_address, mcu_address):
        if (
            address.version != 4
            or address.is_loopback
            or address.is_unspecified
            or address.is_multicast
        ):
            raise RuntimeError(
                "base acceptance endpoints must be non-loopback unicast IPv4"
            )
    if not 1 <= local_port <= 65535 or not 1 <= mcu_port <= 65535:
        raise RuntimeError("base acceptance UDP ports must be in [1, 65535]")
    reports = {
        "step41": validate_prerequisite_acceptance(
            "step41", step41_acceptance
        ),
        "step42": validate_prerequisite_acceptance(
            "step42", step42_acceptance
        ),
        "step43": validate_prerequisite_acceptance(
            "step43", step43_acceptance
        ),
    }
    return reports


def build_base_acceptance_actions(
    base_parameters,
    acceptance_parameters,
    local_ip,
    mcu_ip,
    local_port,
    mcu_port,
    recorder_output,
    acceptance_phase,
    campaign_id,
    hardware_id,
    lower_firmware_id,
    software_baseline,
    operator,
    prerequisite_reports,
):
    """Build the low-speed chain without creating any command publisher."""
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
                "cmd_topic": FINAL_COMMAND_TOPIC,
                "protocol44_base_acceptance_authorized": True,
                "max_vx": 0.10,
                "max_wz": 0.20,
                "publish_tf": False,
            },
        ],
    )
    arbiter = Node(
        package="washbot_bringup",
        executable="cmd_vel_arbiter",
        name="cmd_vel_arbiter",
        output="screen",
        parameters=[acceptance_parameters],
    )
    smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="velocity_smoother",
        output="screen",
        parameters=[acceptance_parameters],
        remappings=[
            ("cmd_vel", "/cmd_vel_selected"),
            ("cmd_vel_smoothed", "/cmd_vel_smoothed"),
        ],
    )
    collision = Node(
        package="nav2_collision_monitor",
        executable="collision_monitor",
        name="collision_monitor",
        output="screen",
        parameters=[acceptance_parameters],
    )
    motion_gate = Node(
        package="washbot_bringup",
        executable="motion_gate",
        name="motion_gate",
        output="screen",
        parameters=[
            acceptance_parameters,
            {
                "output_enabled": True,
                "protocol44_base_acceptance_authorized": True,
            },
        ],
    )
    lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="protocol44_base_acceptance_lifecycle_manager",
        output="screen",
        parameters=[
            {
                "autostart": True,
                "bond_timeout": 4.0,
                "node_names": ["velocity_smoother", "collision_monitor"],
            }
        ],
    )
    recorder_arguments = [
        "--output",
        recorder_output,
        "--real-hardware",
        "--real-motion",
        "--supervised",
        "--acceptance-phase",
        acceptance_phase,
        "--campaign-id",
        campaign_id,
        "--hardware-id",
        hardware_id,
        "--lower-firmware-id",
        lower_firmware_id,
        "--software-baseline",
        software_baseline,
        "--operator",
        operator,
    ]
    for name in ("step41", "step42", "step43"):
        recorder_arguments.extend(
            [f"--{name}-acceptance", prerequisite_reports[name]]
        )
    recorder = Node(
        package="washbot_base_driver",
        executable="protocol44_base_acceptance_recorder",
        name="protocol44_base_acceptance_recorder",
        output="screen",
        arguments=recorder_arguments,
    )
    return [
        base_driver,
        arbiter,
        smoother,
        collision,
        motion_gate,
        lifecycle,
        recorder,
    ]


def _launch_base_acceptance(context, base_parameters, acceptance_parameters):
    names = (
        "local_ip",
        "mcu_ip",
        "local_port",
        "mcu_port",
        "final_command_topic",
        "controlled_input_topic",
        "acceptance_phase",
        "recorder_output",
        "campaign_id",
        "hardware_id",
        "lower_firmware_id",
        "software_baseline",
        "operator",
        "step41_acceptance",
        "step42_acceptance",
        "step43_acceptance",
    )
    values = {
        name: LaunchConfiguration(name).perform(context) for name in names
    }
    boolean_names = (
        "hardware_authorized",
        "real_motion_authorized",
        "supervision_confirmed",
        "physical_estop_confirmed",
        "isolated_test_area_confirmed",
        "lower_firmware_frozen",
        "safety_signoff_confirmed",
        "enable_motion_gate_output",
        "connect_navigation",
    )
    booleans = {
        name: _is_true(LaunchConfiguration(name).perform(context))
        for name in boolean_names
    }
    reports = validate_base_acceptance_options(
        local_ip=values["local_ip"],
        mcu_ip=values["mcu_ip"],
        local_port=int(values["local_port"]),
        mcu_port=int(values["mcu_port"]),
        final_command_topic=values["final_command_topic"],
        controlled_input_topic=values["controlled_input_topic"],
        acceptance_phase=values["acceptance_phase"],
        recorder_output=values["recorder_output"],
        campaign_id=values["campaign_id"],
        hardware_id=values["hardware_id"],
        lower_firmware_id=values["lower_firmware_id"],
        software_baseline=values["software_baseline"],
        operator=values["operator"],
        step41_acceptance=values["step41_acceptance"],
        step42_acceptance=values["step42_acceptance"],
        step43_acceptance=values["step43_acceptance"],
        **booleans,
    )
    return build_base_acceptance_actions(
        base_parameters,
        acceptance_parameters,
        values["local_ip"],
        values["mcu_ip"],
        int(values["local_port"]),
        int(values["mcu_port"]),
        values["recorder_output"],
        values["acceptance_phase"],
        values["campaign_id"],
        values["hardware_id"],
        values["lower_firmware_id"],
        values["software_baseline"],
        values["operator"],
        reports,
    )


def generate_launch_description():
    """Create the default-refusing base-only acceptance launch."""
    base_share = get_package_share_directory("washbot_base_driver")
    bringup_share = get_package_share_directory("washbot_bringup")
    base_parameters = os.path.join(
        base_share, "config", "base_driver_protocol44.yaml"
    )
    acceptance_parameters = os.path.join(
        bringup_share, "config", "protocol44_base_acceptance.yaml"
    )
    arguments = [
        DeclareLaunchArgument("local_ip", default_value="192.168.10.2"),
        DeclareLaunchArgument("mcu_ip", default_value="192.168.10.5"),
        DeclareLaunchArgument("local_port", default_value="20001"),
        DeclareLaunchArgument("mcu_port", default_value="20001"),
        DeclareLaunchArgument("hardware_authorized", default_value="false"),
        DeclareLaunchArgument("real_motion_authorized", default_value="false"),
        DeclareLaunchArgument("supervision_confirmed", default_value="false"),
        DeclareLaunchArgument(
            "physical_estop_confirmed", default_value="false"
        ),
        DeclareLaunchArgument(
            "isolated_test_area_confirmed", default_value="false"
        ),
        DeclareLaunchArgument("lower_firmware_frozen", default_value="false"),
        DeclareLaunchArgument(
            "safety_signoff_confirmed", default_value="false"
        ),
        DeclareLaunchArgument(
            "enable_motion_gate_output", default_value="false"
        ),
        DeclareLaunchArgument("connect_navigation", default_value="false"),
        DeclareLaunchArgument(
            "final_command_topic", default_value=FINAL_COMMAND_TOPIC
        ),
        DeclareLaunchArgument(
            "controlled_input_topic", default_value=CONTROLLED_INPUT_TOPIC
        ),
        DeclareLaunchArgument(
            "acceptance_phase", default_value="NOT_RECORDED"
        ),
        DeclareLaunchArgument("campaign_id", default_value="NOT_RECORDED"),
        DeclareLaunchArgument("hardware_id", default_value="NOT_RECORDED"),
        DeclareLaunchArgument(
            "lower_firmware_id", default_value="NOT_RECORDED"
        ),
        DeclareLaunchArgument(
            "software_baseline", default_value="NOT_RECORDED"
        ),
        DeclareLaunchArgument("operator", default_value="NOT_RECORDED"),
        DeclareLaunchArgument(
            "step41_acceptance", default_value="NOT_RECORDED"
        ),
        DeclareLaunchArgument(
            "step42_acceptance", default_value="NOT_RECORDED"
        ),
        DeclareLaunchArgument(
            "step43_acceptance", default_value="NOT_RECORDED"
        ),
        DeclareLaunchArgument(
            "recorder_output",
            default_value="/tmp/protocol44_step44_base_record.json",
        ),
    ]
    return LaunchDescription(
        arguments
        + [
            OpaqueFunction(
                function=_launch_base_acceptance,
                args=[base_parameters, acceptance_parameters],
            )
        ]
    )
