#!/usr/bin/env python3

import importlib.util
import json
import pathlib
import struct
import sys


TOOLS = pathlib.Path(__file__).resolve().parents[1] / "tools"
RUNNER = pathlib.Path(__file__).resolve().parents[1] / "scripts" / (
    "test_protocol5_loopback.sh"
)


def load_tool(name):
    path = TOOLS / f"{name}.py"
    specification = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(specification)
    assert specification.loader is not None
    sys.modules[specification.name] = module
    specification.loader.exec_module(module)
    return module


loopback = load_tool("protocol5_loopback")
protocol4 = loopback.load_protocol4_tool()


def test_protocol5_golden_vectors_match_formal_protocol():
    device = loopback.encode_device_info(
        protocol4,
        0x1234,
        capability_bits=0x0000000F,
    )
    assert device == bytes.fromhex(
        "AA 55 01 05 34 12 0F 00 "
        "05 00 01 02 03 67 45 0F 00 00 00 EF CD AB 89 A2 68"
    )

    system = loopback.encode_system_state(
        protocol4,
        0x2345,
        0x1122,
        0x3344,
        0x55667788,
        1,
        2,
        1,
        2,
        0xA1B2,
    )
    assert system == bytes.fromhex(
        "AA 55 01 06 45 23 0E 00 "
        "22 11 44 33 88 77 66 55 01 02 01 02 B2 A1 3A 5D"
    )

    imu = loopback.encode_imu_state(protocol4, 0x5678, 0x01020304)
    assert imu == bytes.fromhex(
        "AA 55 01 07 78 56 2C 00 "
        "04 03 02 01 64 00 00 00 CE FF FF FF E8 03 00 00 "
        "00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 "
        "00 00 00 00 4F 26 00 00 0F 03 C4 09 E1 4F"
    )


def test_bad_frame_injections_are_distinct_and_rejected():
    valid = loopback.encode_device_info(protocol4, 7)
    stats = protocol4.ParserStats()
    assert protocol4.decode_datagram(valid, stats) is not None

    crc_bad = loopback.corrupt_crc(valid)
    crc_stats = protocol4.ParserStats()
    assert protocol4.decode_datagram(crc_bad, crc_stats) is None
    assert crc_stats.crc_errors == 1

    length_bad = loopback.corrupt_payload_length(valid)
    length_stats = protocol4.ParserStats()
    assert protocol4.decode_datagram(length_bad, length_stats) is None
    assert length_stats.length_errors == 1


def test_formal_payload_sizes_are_fixed():
    device = loopback.encode_device_info(protocol4, 1)
    system = loopback.encode_system_state(protocol4, 2, 1, 0, 0, 0, 0, 0, 0)
    imu = loopback.encode_imu_state(protocol4, 3, 0)
    assert struct.unpack_from("<H", device, 6)[0] == 15
    assert struct.unpack_from("<H", system, 6)[0] == 14
    assert struct.unpack_from("<H", imu, 6)[0] == 44
    assert device[2] == system[2] == imu[2] == 0x01


def test_protocol5_ultrasonic_uses_four_channel_payload_and_masks():
    parser = loopback.fake_argument_parser(protocol4)
    args = parser.parse_args([
        "--transport", "udp",
        "--run-for", "0.1",
    ])
    controller = loopback.make_protocol5_controller(protocol4, args)
    payload = controller.ultrasonic_state_payload(controller.boot_time)
    values = struct.unpack(loopback.ULTRASONIC_STATE_FORMAT, payload)
    assert struct.calcsize(loopback.ULTRASONIC_STATE_FORMAT) == 25
    assert len(payload) == 25
    assert len(values[1:5]) == 4
    assert values[5] == 0x0F
    controller.command_vx_m_s = 0.05
    assert controller._desired_ultrasonic_active_mask() == 0x06
    controller.command_vx_m_s = -0.05
    assert controller._desired_ultrasonic_active_mask() == 0


def test_acceptance_requires_all_fault_scenarios_and_closed_loops(tmp_path):
    fake = {
        "runtime": {"simulated_reboots": 1},
        "protocol5": {
            "device_info_sent": 2,
            "system_state_sent": 20,
            "imu_state_sent": 100,
            "bad_crc_sent": 1,
            "bad_length_sent": 1,
            "semantic_invalid_sent": 1,
            "disconnect_windows": 1,
            "mode_commands_accepted": 1,
            "camera_commands_accepted": 1,
            "observed_command_sessions": [1, 2, 3],
        },
    }
    host = {"result": "PASS"}
    report = loopback.build_acceptance(fake, host)
    assert report["result"] == "PASS"

    fake["protocol5"]["semantic_invalid_sent"] = 0
    report = loopback.build_acceptance(fake, host)
    assert report["result"] == "FAIL"
    assert report["checks"]["bad_frames_injected"] is False


def test_installed_protocol4_tool_path_supports_extensionless_name(tmp_path):
    installed = tmp_path / "fake_mcu_protocol4"
    installed.write_text("VALUE = 7\n", encoding="utf-8")
    module = loopback.load_protocol4_tool(tmp_path)
    assert module.VALUE == 7


def test_runner_tracks_actual_fake_and_driver_processes():
    source = RUNNER.read_text(encoding="utf-8")
    assert "ros2 run" not in source
    assert '"${loopback_executable}" fake' in source
    assert '"${base_executable}" --ros-args' in source
    assert 'kill -TERM "${driver_pid}"' in source
