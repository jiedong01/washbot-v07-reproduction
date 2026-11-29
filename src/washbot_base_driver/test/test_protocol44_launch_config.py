#!/usr/bin/env python3
"""Static contracts for versioned Protocol 4.4 base configuration."""

from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = PACKAGE_ROOT / "config" / "base_driver.yaml"
PROTOCOL44_CONFIG = (
    PACKAGE_ROOT / "config" / "base_driver_protocol44.yaml"
)
NODE_SOURCE = PACKAGE_ROOT / "src" / "base_driver_node.cpp"


def load_parameters(path):
    """Load one base-driver ROS parameter file."""
    value = yaml.safe_load(path.read_text(encoding="utf-8"))
    return value["base_driver_node"]["ros__parameters"]


def test_protocol44_config_freezes_profile_and_watchdogs():
    """Protocol 4.4 timing is explicit instead of profile-inferred."""
    parameters = load_parameters(PROTOCOL44_CONFIG)

    assert parameters["protocol_version"] == "4.4"
    assert parameters["transport"] == "udp"
    assert parameters["command_send_rate"] == 50.0
    assert parameters["cmd_timeout_ms"] == 100
    assert parameters["valid_ms"] == 100
    assert parameters["state_timeout_ms"] == 500
    assert parameters["session_id"] == 0


def test_protocol44_product_config_has_one_final_command_entry():
    """The product config names only the gated final velocity endpoint."""
    parameters = load_parameters(PROTOCOL44_CONFIG)
    source = NODE_SOURCE.read_text(encoding="utf-8")

    assert parameters["cmd_topic"] == "/cmd_vel_final"
    assert parameters["protocol44_base_acceptance_authorized"] is False
    assert source.count(
        "create_subscription<geometry_msgs::msg::Twist>"
    ) == 1
    assert (
        "create_subscription<washbot_msgs::msg::MotionCommand>" not in source
    )
    assert "base-acceptance authorization" in source


def test_protocol44_config_preserves_tf_and_maintenance_contract():
    """Version selection cannot silently change TF or transaction policy."""
    default = load_parameters(DEFAULT_CONFIG)
    parameters = load_parameters(PROTOCOL44_CONFIG)

    assert parameters["publish_tf"] is default["publish_tf"] is False
    assert parameters["odom_frame"] == default["odom_frame"]
    assert parameters["base_frame"] == default["base_frame"]
    assert parameters["maintenance_response_timeout_ms"] == 250
    assert parameters["maintenance_retry_backoff_ms"] == 50
    assert parameters["maintenance_max_attempts"] == 3
    assert parameters["maintenance_persist_reboot_timeout_ms"] == 30000


def test_legacy_default_remains_a_rollback_configuration():
    """Installing Protocol 4.4 must not overwrite the 4.1-4.3 default."""
    parameters = load_parameters(DEFAULT_CONFIG)

    assert parameters["protocol_version"] == "4.2"
    assert parameters["cmd_topic"] == "/cmd_vel"
    assert parameters["command_send_rate"] == 0.0
    assert parameters["cmd_timeout_ms"] == 0
    assert parameters["valid_ms"] == 0
