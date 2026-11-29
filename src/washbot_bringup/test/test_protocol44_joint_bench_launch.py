#!/usr/bin/env python3
"""Static contracts for the explicitly authorized joint bench launch."""

import importlib.util
from pathlib import Path

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_PATH = (
    PACKAGE_ROOT / "launch" / "washbot_protocol44_joint_bench.launch.py"
)


def load_launch_module():
    specification = importlib.util.spec_from_file_location(
        "washbot_protocol44_joint_bench_launch", LAUNCH_PATH
    )
    module = importlib.util.module_from_spec(specification)
    assert specification.loader is not None
    specification.loader.exec_module(module)
    return module


def valid_options(module):
    return {
        "command_topic": module.JOINT_BENCH_COMMAND_TOPIC,
        "local_ip": "192.168.10.2",
        "mcu_ip": "192.168.10.5",
        "local_port": 20001,
        "mcu_port": 20001,
        "hardware_authorized": True,
        "mechanical_isolation_confirmed": True,
        "connect_upper_velocity_sources": False,
        "enable_motion_gate_output": False,
        "isolation_method": "wheels_raised",
        "recorder_output": "/tmp/protocol44_step41_record.json",
    }


def test_joint_bench_requires_explicit_authorization_and_isolation():
    module = load_launch_module()
    options = valid_options(module)
    module.validate_joint_bench_options(**options)

    for key in ("hardware_authorized", "mechanical_isolation_confirmed"):
        unsafe = dict(options)
        unsafe[key] = False
        with pytest.raises(RuntimeError):
            module.validate_joint_bench_options(**unsafe)


@pytest.mark.parametrize(
    "key,value",
    [
        ("command_topic", "/cmd_vel_final"),
        ("local_ip", "127.0.0.1"),
        ("mcu_ip", "127.0.0.1"),
        ("connect_upper_velocity_sources", True),
        ("enable_motion_gate_output", True),
        ("isolation_method", "fake"),
        ("recorder_output", "relative.json"),
    ],
)
def test_joint_bench_rejects_motion_or_unsafe_options(key, value):
    module = load_launch_module()
    options = valid_options(module)
    options[key] = value
    with pytest.raises(RuntimeError):
        module.validate_joint_bench_options(**options)


def test_joint_bench_builds_only_locked_base_gate_and_recorder():
    module = load_launch_module()
    actions = module.build_joint_bench_actions(
        "/tmp/base.yaml",
        "/tmp/motion.yaml",
        module.JOINT_BENCH_COMMAND_TOPIC,
        "192.168.10.2",
        "192.168.10.5",
        20001,
        20001,
        "/tmp/record.json",
        "wheels_raised",
        "robot",
        "lower",
        "software",
    )
    source = LAUNCH_PATH.read_text(encoding="utf-8")

    assert len(actions) == 3
    assert '"output_enabled": False' in source
    assert "executable=\"protocol44_bench_recorder\"" in source
    assert "executable=\"cmd_vel_arbiter\"" not in source
    assert "package=\"nav2_" not in source
