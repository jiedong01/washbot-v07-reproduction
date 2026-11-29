#!/usr/bin/env python3
"""Static contracts for the Protocol 4.4 maintenance bench launch."""

import importlib.util
from pathlib import Path

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_PATH = (
    PACKAGE_ROOT
    / "launch"
    / "washbot_protocol44_maintenance_bench.launch.py"
)


def load_launch_module():
    specification = importlib.util.spec_from_file_location(
        "washbot_protocol44_maintenance_bench_launch", LAUNCH_PATH
    )
    module = importlib.util.module_from_spec(specification)
    assert specification.loader is not None
    specification.loader.exec_module(module)
    return module


def valid_options(module):
    return {
        "command_topic": module.MAINTENANCE_COMMAND_TOPIC,
        "local_ip": "192.168.10.2",
        "mcu_ip": "192.168.10.5",
        "local_port": 20001,
        "mcu_port": 20001,
        "hardware_authorized": True,
        "mechanical_isolation_confirmed": True,
        "supervision_confirmed": True,
        "known_good_snapshot_confirmed": True,
        "connect_upper_velocity_sources": False,
        "enable_motion_gate_output": False,
        "automate_maintenance_writes": False,
        "software_power_control": False,
        "isolation_method": "wheels_raised",
        "recorder_output": "/tmp/protocol44_step43_record.json",
        "campaign_id": "campaign-001",
        "hardware_id": "base-001",
        "lower_firmware_id": "lower-001",
        "operator": "operator-001",
    }


def test_maintenance_bench_requires_all_human_confirmations():
    module = load_launch_module()
    options = valid_options(module)
    module.validate_maintenance_bench_options(**options)

    for key in (
        "hardware_authorized",
        "mechanical_isolation_confirmed",
        "supervision_confirmed",
        "known_good_snapshot_confirmed",
    ):
        unsafe = dict(options)
        unsafe[key] = False
        with pytest.raises(RuntimeError):
            module.validate_maintenance_bench_options(**unsafe)


@pytest.mark.parametrize(
    "key,value",
    [
        ("command_topic", "/cmd_vel_final"),
        ("local_ip", "127.0.0.1"),
        ("mcu_ip", "127.0.0.1"),
        ("connect_upper_velocity_sources", True),
        ("enable_motion_gate_output", True),
        ("automate_maintenance_writes", True),
        ("software_power_control", True),
        ("isolation_method", "fake"),
        ("recorder_output", "relative.json"),
        ("campaign_id", "NOT_RECORDED"),
        ("lower_firmware_id", "LOCAL_FAKE"),
    ],
)
def test_maintenance_bench_rejects_unsafe_options(key, value):
    module = load_launch_module()
    options = valid_options(module)
    options[key] = value
    with pytest.raises(RuntimeError):
        module.validate_maintenance_bench_options(**options)


def test_launch_builds_only_locked_base_gate_and_read_only_recorder():
    module = load_launch_module()
    actions = module.build_maintenance_bench_actions(
        "/tmp/base.yaml",
        "/tmp/motion.yaml",
        module.MAINTENANCE_COMMAND_TOPIC,
        "192.168.10.2",
        "192.168.10.5",
        20001,
        20001,
        "/tmp/record.json",
        "wheels_raised",
        "campaign",
        "robot",
        "lower",
        "software",
        "operator",
    )
    source = LAUNCH_PATH.read_text(encoding="utf-8")

    assert len(actions) == 3
    assert '"output_enabled": False' in source
    assert "executable=\"protocol44_maintenance_recorder\"" in source
    assert "executable=\"cmd_vel_arbiter\"" not in source
    assert "create_client" not in source
    assert "package=\"nav2_" not in source
