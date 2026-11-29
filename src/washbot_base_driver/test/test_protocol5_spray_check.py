import ast
import importlib.util
from pathlib import Path
import struct

import pytest


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "spray_check", ROOT / "tools" / "protocol5_spray_check.py")
CHECK = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CHECK)


def test_specification_golden_state():
    wire = bytes.fromhex("AA 55 01 15 9B 78 07 00 F4 01 E8 03 01 01 03 49 2C")
    kind, sequence, payload = CHECK.decode_wire(wire)
    assert (kind, sequence) == (0x15, 0x789B)
    assert struct.unpack("<HHBBB", payload) == (500, 1000, 1, 1, 3)


@pytest.mark.parametrize("wire,error", [
    ("AA 55 01 15 9B 78 07 00 F4 01 E8 03 01 01 03 49 2D", "crc"),
    ("AA 55 01 15 9B 78 07 00 F4 01 E8 03 01 01 03 49", "frame_length"),
    ("AA 55 05 15 9B 78 07 00 F4 01 E8 03 01 01 03 49 2C", "version"),
    ("AA 55 01 15 9A 78 08 00 44 33 F4 01 E8 03 01 01 16 12", "payload_length"),
])
def test_invalid_wire_is_not_success(wire, error):
    with pytest.raises(ValueError, match=error):
        CHECK.decode_wire(bytes.fromhex(wire))


def test_invalid_water_not_accepted():
    data = bytearray.fromhex("AA 55 01 15 9B 78 07 00 F4 01 E8 03 02 01 03")
    data.extend(struct.pack("<H", CHECK.crc16(data)))
    with pytest.raises(ValueError, match="spray_semantic"):
        CHECK.decode_wire(data)


def test_sequence_duplicate_old_and_wrap():
    stream = CHECK.Stream()
    stream.observe("first", 65535, modular=True)
    stream.observe("duplicate", 65535, modular=True)
    stream.observe("old", 65534, modular=True)
    assert stream.last == "first"
    assert stream.rejected == 2
    stream.observe("wrapped", 0, modular=True)
    assert stream.last == "wrapped"
    assert len(stream.times) == 2


def test_no_data_fails():
    report = CHECK.Report()
    CHECK.Stream().assess(report, "SPRAY", 0.3)
    assert report.failed


def test_auto_without_driver_uses_receive_only_udp():
    assert CHECK.select_source("auto", []) == "udp"


def test_auto_with_one_driver_uses_ros():
    assert CHECK.select_source("auto", [{"pid": 123, "environment": {}}]) == "ros"


def test_auto_with_multiple_drivers_refuses_to_guess():
    with pytest.raises(RuntimeError, match="多个"):
        CHECK.select_source("auto", [{"pid": 123}, {"pid": 456}])


def test_explicit_ros_does_not_silently_fallback():
    assert CHECK.select_source("ros", []) == "ros"


def test_driver_discovery_environment_is_observer_local(monkeypatch):
    environment = {"ROS_DOMAIN_ID": "77", "ROS_LOCALHOST_ONLY": "1",
                   "RMW_IMPLEMENTATION": "old", "UNRELATED": "preserved"}
    monkeypatch.setattr(CHECK.os, "environ", environment)
    CHECK.match_driver_environment({"ROS_DOMAIN_ID": "8", "ROS_LOCALHOST_ONLY": "0"})
    assert environment["ROS_DOMAIN_ID"] == "8"
    assert environment["ROS_LOCALHOST_ONLY"] == "0"
    assert "RMW_IMPLEMENTATION" not in environment
    assert environment["UNRELATED"] == "preserved"


def test_unset_driver_environment_uses_ros_defaults(monkeypatch):
    environment = {"ROS_DOMAIN_ID": "77", "ROS_LOCALHOST_ONLY": "1"}
    monkeypatch.setattr(CHECK.os, "environ", environment)
    CHECK.match_driver_environment({})
    assert environment["ROS_DOMAIN_ID"] == "0"
    assert environment["ROS_LOCALHOST_ONLY"] == "0"


def test_observer_has_no_actuation_calls():
    tree = ast.parse((ROOT / "tools" / "protocol5_spray_check.py").read_text())
    forbidden = {"send", "sendto", "sendall", "publish", "create_publisher",
                 "create_client", "call_async", "setsockopt", "Popen", "system"}
    calls = {node.func.attr for node in ast.walk(tree)
             if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)}
    assert not calls & forbidden


def test_spray_revoke_is_in_protocol5_not_protocol44():
    source = (ROOT / "src" / "base_driver_node.cpp").read_text()
    protocol44 = source.split("void apply_protocol44_transition(", 1)[1].split(
        "void reset_protocol5_sequence_type", 1)[0]
    protocol5 = source.split("void apply_protocol5_transition(", 1)[1].split(
        "void synchronize_protocol5_mode_state", 1)[0]
    assert "spray_controller_" not in protocol44
    assert 'spray_controller_->revoke("runtime_context_invalidated")' in protocol5
    assert "transition.invalidate_command" in protocol5
