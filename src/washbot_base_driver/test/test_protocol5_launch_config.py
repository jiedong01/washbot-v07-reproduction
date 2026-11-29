#!/usr/bin/env python3
"""Contracts for the installed Protocol 5 base-driver profile."""

import importlib.util
from pathlib import Path

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = PACKAGE_ROOT / "config" / "base_driver_protocol5.yaml"
LAUNCH_PATH = PACKAGE_ROOT / "launch" / "base_driver.launch.py"
NODE_SOURCE = PACKAGE_ROOT / "src" / "base_driver_node.cpp"


def load_parameters():
    value = yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))
    return value["base_driver_node"]["ros__parameters"]


def load_launch_module():
    specification = importlib.util.spec_from_file_location(
        "base_driver_launch", LAUNCH_PATH
    )
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def test_protocol5_config_freezes_topics_and_timing():
    parameters = load_parameters()

    assert parameters["protocol_version"] == "5.0"
    assert parameters["transport"] == "udp"
    assert parameters["cmd_topic"] == "/cmd_vel_final"
    assert parameters["device_info_topic"] == "/base/device_info"
    assert parameters["system_state_topic"] == "/base/system_state"
    assert parameters["mode_command_topic"] == "/base/mode_command"
    assert parameters["camera_command_topic"] == "/base/camera_command"
    assert parameters["imu_topic"] == "/imu/data"
    assert parameters["imu_raw_topic"] == "/imu/data_raw"
    assert parameters["imu_stale_threshold_ms"] == 200
    assert parameters["mode_command_resend_ms"] == 1000


def test_protocol5_config_preserves_single_safe_velocity_entry():
    parameters = load_parameters()
    source = NODE_SOURCE.read_text(encoding="utf-8")

    assert parameters["publish_tf"] is False
    assert parameters["protocol44_base_acceptance_authorized"] is False
    assert source.count(
        "create_subscription<geometry_msgs::msg::Twist>"
    ) == 1


def test_launch_resolves_only_compatible_installed_profiles():
    module = load_launch_module()

    assert module.resolve_base_configuration(
        "/share", "auto", "5.0"
    ).endswith("/config/base_driver_protocol5.yaml")
    assert module.resolve_base_configuration(
        "/share", "protocol44", "4.4"
    ).endswith("/config/base_driver_protocol44.yaml")
    with pytest.raises(RuntimeError):
        module.resolve_base_configuration("/share", "protocol5", "4.4")
    with pytest.raises(RuntimeError):
        module.resolve_base_configuration("/share", "../unsafe", "5.0")


def test_protocol5_diagnostics_are_split_by_fault_domain():
    source = NODE_SOURCE.read_text(encoding="utf-8")

    for name in (
        "communication",
        "base",
        "ultrasonic",
        "device_info",
        "system_state",
        "mode_camera_echo",
        "errors",
    ):
        assert f'"washbot_base_driver/protocol5/{name}"' in source
    assert 'std::string("washbot_base_driver/protocol5/") + sensor_name' in (
        source
    )
    assert '"imu", inertial_snapshot.imu' in source
    assert '"gyro", inertial_snapshot.gyro' not in source
