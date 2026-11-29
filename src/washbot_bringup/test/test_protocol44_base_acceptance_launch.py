#!/usr/bin/env python3
"""Static safety contracts for the Protocol 4.4 base acceptance launch."""

import hashlib
import importlib.util
import json
from pathlib import Path

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_PATH = (
    PACKAGE_ROOT / "launch" / "washbot_protocol44_base_acceptance.launch.py"
)


def load_launch_module():
    """Load launch validation helpers without creating ROS processes."""
    specification = importlib.util.spec_from_file_location(
        "washbot_protocol44_base_acceptance_launch", LAUNCH_PATH
    )
    module = importlib.util.module_from_spec(specification)
    assert specification.loader is not None
    specification.loader.exec_module(module)
    return module


def write_report(path, schema, real_motion=False, real_power_cycle=False):
    """Create a minimal hash-protected prerequisite report for launch tests."""
    value = {
        "schema": schema,
        "result": "PASS",
        "real_hardware": True,
        "real_motion": real_motion,
        "real_power_cycle": real_power_cycle,
        "failures": [],
    }
    payload = dict(value)
    value["content_sha256"] = hashlib.sha256(
        json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    ).hexdigest()
    path.write_text(json.dumps(value), encoding="utf-8")


def valid_options(module, tmp_path):
    """Return an explicitly confirmed low-speed acceptance configuration."""
    reports = {}
    for name, motion, power in (
        ("step41", False, False),
        ("step42", True, False),
        ("step43", False, True),
    ):
        path = tmp_path / f"{name}.json"
        write_report(path, module.PREREQUISITE_SCHEMAS[name], motion, power)
        reports[name] = str(path)
    options = {
        "local_ip": "192.168.10.2",
        "mcu_ip": "192.168.10.5",
        "local_port": 20001,
        "mcu_port": 20001,
        "hardware_authorized": True,
        "real_motion_authorized": True,
        "supervision_confirmed": True,
        "physical_estop_confirmed": True,
        "isolated_test_area_confirmed": True,
        "lower_firmware_frozen": True,
        "safety_signoff_confirmed": True,
        "enable_motion_gate_output": True,
        "connect_navigation": False,
        "final_command_topic": module.FINAL_COMMAND_TOPIC,
        "controlled_input_topic": module.CONTROLLED_INPUT_TOPIC,
        "acceptance_phase": "low_speed_dry",
        "recorder_output": str(tmp_path / "record.json"),
        "campaign_id": "campaign-001",
        "hardware_id": "base-001",
        "lower_firmware_id": "lower-001",
        "software_baseline": "software-001",
        "operator": "operator-001",
        "step41_acceptance": reports["step41"],
        "step42_acceptance": reports["step42"],
        "step43_acceptance": reports["step43"],
    }
    return options


def test_launch_requires_all_real_safety_confirmations(tmp_path):
    """Reject the default or a partial authorization."""
    module = load_launch_module()
    options = valid_options(module, tmp_path)
    assert set(module.validate_base_acceptance_options(**options)) == {
        "step41",
        "step42",
        "step43",
    }
    for key in (
        "hardware_authorized",
        "real_motion_authorized",
        "supervision_confirmed",
        "physical_estop_confirmed",
        "isolated_test_area_confirmed",
        "lower_firmware_frozen",
        "safety_signoff_confirmed",
    ):
        unsafe = dict(options)
        unsafe[key] = False
        with pytest.raises(RuntimeError):
            module.validate_base_acceptance_options(**unsafe)


@pytest.mark.parametrize(
    "key,value",
    [
        ("local_ip", "127.0.0.1"),
        ("mcu_ip", "127.0.0.1"),
        ("connect_navigation", True),
        ("enable_motion_gate_output", False),
        ("final_command_topic", "/cmd_vel_selected"),
        ("controlled_input_topic", "/cmd_vel_teleop"),
        ("acceptance_phase", "NOT_RECORDED"),
        ("recorder_output", "relative.json"),
        ("lower_firmware_id", "NOT_RECORDED"),
        ("software_baseline", "NOT_RECORDED"),
    ],
)
def test_launch_rejects_bypass_or_unidentified_options(tmp_path, key, value):
    """Network, topic, output, and identity changes fail closed."""
    module = load_launch_module()
    options = valid_options(module, tmp_path)
    options[key] = value
    with pytest.raises(RuntimeError):
        module.validate_base_acceptance_options(**options)


def test_launch_builds_unique_chain_without_navigation_or_input_publisher(
    tmp_path,
):
    """The launch owns the gate/base chain but no controlled command source."""
    module = load_launch_module()
    options = valid_options(module, tmp_path)
    reports = module.validate_base_acceptance_options(**options)
    actions = module.build_base_acceptance_actions(
        "/tmp/base.yaml",
        "/tmp/acceptance.yaml",
        options["local_ip"],
        options["mcu_ip"],
        options["local_port"],
        options["mcu_port"],
        options["recorder_output"],
        options["acceptance_phase"],
        options["campaign_id"],
        options["hardware_id"],
        options["lower_firmware_id"],
        "software-001",
        options["operator"],
        reports,
    )
    source = LAUNCH_PATH.read_text(encoding="utf-8")

    assert len(actions) == 7
    assert '"cmd_topic": FINAL_COMMAND_TOPIC' in source
    assert "executable=\"protocol44_base_acceptance_recorder\"" in source
    assert "executable=\"cmd_vel_arbiter\"" in source
    assert "washbot_navigation.launch.py" not in source
    assert "package=\"nav2_bringup\"" not in source
    assert '"software_baseline", default_value="NOT_RECORDED"' in source
