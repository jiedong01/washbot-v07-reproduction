#!/usr/bin/env python3
"""Create local step 4.1 evidence or validate a reviewed real bench run."""

from __future__ import annotations

import argparse
import hashlib
import importlib.machinery
import importlib.util
import json
import pathlib
import struct
import sys
from typing import Dict, List, Optional, Sequence, Tuple


PCAP_LINKTYPE_USER0 = 147
RECORD_SCHEMA = "washbot.protocol44.step41-bench-record.v1"
REVIEW_SCHEMA = "washbot.protocol44.step41-review.v1"
REQUIRED_TEST_CASES = (
    "wire_version_and_crc",
    "sequence_duplicate",
    "sequence_old",
    "sequence_wrap",
    "old_session_rejected",
    "bad_crc_and_session_rejected",
    "upper_restart",
    "lower_restart",
    "disconnect_100ms",
    "disconnect_500ms",
    "stop_rearm_order",
    "zero_actual_velocity",
)
REQUIRED_SIGNOFF_ROLES = (
    "upper_computer",
    "lower_controller",
    "hardware_safety",
    "test",
)
LOCAL_FAKE_REQUIREMENTS = {
    "wire_version_and_crc": ("crc_error", "wrong_version"),
    "sequence_duplicate_old_wrap": ("sequence_duplicate_old_wrap",),
    "session_and_stop_establishment": (
        "wrong_session",
        "new_session_requires_stop",
    ),
    "upper_restart": ("upper_restart",),
    "lower_restart": ("lower_restart",),
    "watchdog_and_hard_timeout": ("watchdog_and_hard_timeout",),
}


def sha256_file(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def content_hash(report: Dict[str, object]) -> str:
    payload = dict(report)
    payload.pop("content_sha256", None)
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def load_object(path: pathlib.Path) -> Dict[str, object]:
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"{path} top level must be an object")
    return value


def load_tool(name: str):
    path = pathlib.Path(__file__).resolve().parent / f"{name}.py"
    if not path.is_file():
        path = pathlib.Path(__file__).resolve().parent / name
    module_name = f"protocol44_step41_{name}"
    loader = importlib.machinery.SourceFileLoader(module_name, str(path))
    specification = importlib.util.spec_from_loader(
        module_name, loader
    )
    if specification is None or specification.loader is None:
        raise RuntimeError(f"cannot load {path}")
    module = importlib.util.module_from_spec(specification)
    sys.modules[specification.name] = module
    specification.loader.exec_module(module)
    return module


def sequence_classification(previous: int, current: int) -> str:
    delta = (current - previous) & 0xFFFF
    if delta == 0:
        return "duplicate"
    if delta <= 0x7FFF:
        return "wrap" if current < previous else "new"
    return "old"


def protocol_frame_fields(packet: bytes) -> Optional[Tuple[int, int, int]]:
    if len(packet) < 10 or packet[:2] != b"\xAA\x55":
        return None
    payload_length = struct.unpack_from("<H", packet, 6)[0]
    if len(packet) != 10 + payload_length:
        return None
    return packet[2], packet[3], struct.unpack_from("<H", packet, 4)[0]


def command_is_nonzero(packet: bytes) -> bool:
    fields = protocol_frame_fields(packet)
    if fields is None or fields[1] != 0x01 or len(packet) < 20:
        return False
    _session, vx_mm_s, wz_mrad_s, _valid_ms, _mode, _flags = (
        struct.unpack_from("<HhhHBB", packet, 8)
    )
    return vx_mm_s != 0 or wz_mrad_s != 0


def summarize_pcap(path: pathlib.Path) -> Dict[str, object]:
    data = path.read_bytes()
    if len(data) < 24:
        raise ValueError("pcap is shorter than the global header")
    magic, major, minor, _zone, _accuracy, _snaplen, link_type = (
        struct.unpack_from("<IHHIIII", data, 0)
    )
    if magic != 0xA1B2C3D4 or (major, minor) != (2, 4):
        raise ValueError("pcap global header is unsupported")
    if link_type != PCAP_LINKTYPE_USER0:
        raise ValueError("pcap link type must be DLT_USER0")

    offset = 24
    records = 0
    directions = {"host_to_lower": 0, "lower_to_host": 0}
    valid_frames = 0
    invalid_frames = 0
    nonzero_command_frames = 0
    versions = set()
    message_types: Dict[str, int] = {}
    sequence_counts = {"duplicate": 0, "old": 0, "wrap": 0}
    previous_sequences: Dict[Tuple[str, int], int] = {}
    proxy = load_tool("protocol44_network_fault_proxy")
    while offset < len(data):
        if offset + 16 > len(data):
            raise ValueError("pcap contains a truncated record header")
        _seconds, _micros, captured_length, original_length = struct.unpack_from(
            "<IIII", data, offset
        )
        offset += 16
        if captured_length != original_length or offset + captured_length > len(data):
            raise ValueError("pcap contains a truncated record")
        record = data[offset:offset + captured_length]
        offset += captured_length
        if not record or record[0:1] not in (b"H", b"L"):
            raise ValueError("pcap record lacks the Protocol 4.4 direction prefix")
        direction = "host_to_lower" if record[0:1] == b"H" else "lower_to_host"
        packet = record[1:]
        directions[direction] += 1
        records += 1
        fields = protocol_frame_fields(packet)
        if fields is not None:
            version, message_type, sequence = fields
            versions.add(version)
            key = f"0x{message_type:02X}"
            message_types[key] = message_types.get(key, 0) + 1
            sequence_key = (direction, message_type)
            previous = previous_sequences.get(sequence_key)
            if previous is not None:
                classification = sequence_classification(previous, sequence)
                if classification in sequence_counts:
                    sequence_counts[classification] += 1
                if classification in ("new", "wrap"):
                    previous_sequences[sequence_key] = sequence
            else:
                previous_sequences[sequence_key] = sequence
        if proxy.valid_protocol_frame(packet):
            valid_frames += 1
        else:
            invalid_frames += 1
        if direction == "host_to_lower" and command_is_nonzero(packet):
            nonzero_command_frames += 1

    return {
        "path": str(path),
        "sha256": sha256_file(path),
        "link_type": "DLT_USER0",
        "records": records,
        "directions": directions,
        "valid_frames": valid_frames,
        "invalid_frames": invalid_frames,
        "wire_versions": [f"0x{value:02X}" for value in sorted(versions)],
        "message_types": message_types,
        "sequence_classifications": sequence_counts,
        "nonzero_command_frames": nonzero_command_frames,
    }


def build_local_report(
    pcap_path: pathlib.Path, software_baseline: str
) -> Dict[str, object]:
    probe = load_tool("protocol44_fake_probe")
    proxy = load_tool("protocol44_network_fault_proxy")
    fake_scenarios = probe.run_scenarios()
    requirements: Dict[str, Dict[str, object]] = {}
    for requirement, scenario_names in LOCAL_FAKE_REQUIREMENTS.items():
        passed = all(
            fake_scenarios.get(name, {}).get("result") == "PASS"
            for name in scenario_names
        )
        requirements[requirement] = {
            "result": "PASS" if passed else "FAIL",
            "scenarios": list(scenario_names),
        }

    pcap_path.parent.mkdir(parents=True, exist_ok=True)
    writer = proxy.PcapWriter(pcap_path)
    packets = [
        proxy.encode_test_cmd(0xFFFF),
        proxy.encode_test_cmd(0),
        proxy.encode_test_cmd(0),
        proxy.encode_test_cmd(0xFFFF),
    ]
    corrupted = bytearray(proxy.encode_test_cmd(1))
    corrupted[-1] ^= 0x01
    packets.append(bytes(corrupted))
    wrong_version = bytearray(proxy.encode_test_cmd(2))
    wrong_version[2] = 0x44
    wrong_version[-2:] = struct.pack(
        "<H", proxy.crc16_modbus(wrong_version[:-2])
    )
    packets.append(bytes(wrong_version))
    for index, packet in enumerate(packets):
        writer.write("host_to_lower", packet, 1.0 + index * 0.01)
    writer.write("lower_to_host", proxy.encode_test_cmd(10), 1.1)
    writer.close()
    pcap = summarize_pcap(pcap_path)
    network_checks = {
        "pcap_has_both_directions": all(
            int(value) > 0 for value in pcap["directions"].values()
        ),
        "duplicate_recorded": (
            pcap["sequence_classifications"]["duplicate"] > 0
        ),
        "old_recorded": pcap["sequence_classifications"]["old"] > 0,
        "wrap_recorded": pcap["sequence_classifications"]["wrap"] > 0,
        "invalid_frame_recorded": pcap["invalid_frames"] > 0,
        "zero_command_only": pcap["nonzero_command_frames"] == 0,
    }
    passed = all(
        item["result"] == "PASS" for item in requirements.values()
    ) and all(network_checks.values())
    report: Dict[str, object] = {
        "schema": "washbot.protocol44.step41-local-evidence.v1",
        "result": "PASS" if passed else "FAIL",
        "stage": "4.1-local-development",
        "software_baseline": software_baseline,
        "real_hardware": False,
        "real_motion": False,
        "joint_bench_acceptance": "NOT_TESTED",
        "motion_pass_is_never_inferred_automatically": True,
        "requirements": requirements,
        "network_checks": network_checks,
        "pcap": pcap,
        "deployment_locks": {
            "final_motion_chain_ready": False,
            "motion_gate_output_enabled": False,
            "base_driver_cmd_vel_final_connected": False,
        },
        "limitations": [
            "fake lower controller only",
            "no physical boot or network disconnect",
            "does not satisfy the real step 4.1 completion criteria",
        ],
    }
    report["content_sha256"] = content_hash(report)
    return report


def validate_record(record: Dict[str, object], failures: List[str]) -> None:
    if record.get("schema") != RECORD_SCHEMA:
        failures.append("record schema mismatch")
    if record.get("result") != "SUPERVISED_RECORD_REQUIRES_REVIEW":
        failures.append("record result must require supervised review")
    if record.get("motion_pass_is_never_inferred_automatically") is not True:
        failures.append("record permits automatic PASS inference")
    if record.get("content_sha256") != content_hash(record):
        failures.append("record content_sha256 mismatch")
    if record.get("real_hardware") is not True:
        failures.append("record must come from real hardware")
    if record.get("real_motion") is not False:
        failures.append("step 4.1 record must be zero-motion")
    if record.get("mechanical_isolation_confirmed") is not True:
        failures.append("mechanical isolation was not confirmed")
    if record.get("isolation_method") not in (
        "wheels_raised",
        "drive_disabled",
        "mechanically_disconnected",
    ):
        failures.append("record isolation method is not a physical safe method")
    contract = record.get("safety_contract")
    expected_contract = {
        "read_only_recorder": True,
        "publishes_velocity": False,
        "command_topic": "/protocol44/joint_bench/base_cmd",
        "motion_gate_output_enabled": False,
        "final_motion_chain_ready": False,
    }
    if contract != expected_contract:
        failures.append("record safety contract mismatch")
    summary = record.get("summary")
    if not isinstance(summary, dict):
        failures.append("record summary must be an object")
        return
    for key in ("base_samples", "link_transitions", "diagnostic_changes"):
        if int(summary.get(key, 0) or 0) <= 0:
            failures.append(f"record summary.{key} must be positive")
    if int(summary.get("nonzero_actual_samples", -1)) != 0:
        failures.append("record contains non-zero actual velocity")
    maximum = summary.get("maximum_actual_abs")
    if not isinstance(maximum, dict) or any(
        int(value) != 0 for value in maximum.values()
    ):
        failures.append("record maximum actual velocity is not zero")
    if len(summary.get("boot_ids", [])) < 2:
        failures.append("record does not contain a lower reboot transition")
    if len(summary.get("session_ids", [])) < 2:
        failures.append("record does not contain session replacement")
    collections = {
        "base_samples": "base_state",
        "link_transitions": "link_state",
        "inhibit_transitions": "motion_inhibit",
        "diagnostic_changes": "diagnostic_changes",
        "sequence_events": "sequence_events",
    }
    for summary_key, record_key in collections.items():
        values = record.get(record_key)
        if not isinstance(values, list):
            failures.append(f"record {record_key} must be an array")
        elif int(summary.get(summary_key, -1) or 0) != len(values):
            failures.append(f"record summary.{summary_key} count mismatch")


def validate_reviewed_run(
    record_path: pathlib.Path,
    review_path: pathlib.Path,
    pcap_path: pathlib.Path,
) -> Dict[str, object]:
    failures: List[str] = []
    try:
        record = load_object(record_path)
        review = load_object(review_path)
        pcap = summarize_pcap(pcap_path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        return {"result": "FAIL", "failures": [str(error)]}
    validate_record(record, failures)
    if review.get("schema") != REVIEW_SCHEMA:
        failures.append("review schema mismatch")
    if review.get("result") != "PASS":
        failures.append("review result must be PASS")
    if review.get("real_hardware") is not True:
        failures.append("review real_hardware must be true")
    if review.get("mechanical_isolation_confirmed") is not True:
        failures.append("review must confirm mechanical isolation")
    if not str(review.get("reviewed_at", "")).strip():
        failures.append("reviewed_at must not be empty")
    if review.get("evidence_sha256") != sha256_file(record_path):
        failures.append("review evidence_sha256 mismatch")
    if review.get("pcap_sha256") != pcap["sha256"]:
        failures.append("review pcap_sha256 mismatch")
    cases = review.get("test_cases")
    if not isinstance(cases, dict):
        failures.append("review test_cases must be an object")
        cases = {}
    for name in REQUIRED_TEST_CASES:
        if cases.get(name) != "PASS":
            failures.append(f"review test_cases.{name} must be PASS")
    signoff = review.get("signoff")
    if not isinstance(signoff, dict):
        failures.append("review signoff must be an object")
        signoff = {}
    for role in REQUIRED_SIGNOFF_ROLES:
        value = signoff.get(role)
        if not isinstance(value, dict):
            failures.append(f"review signoff.{role} must be an object")
            continue
        if value.get("status") != "SIGNED":
            failures.append(f"review signoff.{role}.status must be SIGNED")
        if not str(value.get("reviewed_by", "")).strip():
            failures.append(f"review signoff.{role}.reviewed_by must not be empty")
    if int(pcap["records"]) <= 0:
        failures.append("pcap contains no records")
    if not all(int(value) > 0 for value in pcap["directions"].values()):
        failures.append("pcap must contain both traffic directions")
    if int(pcap["nonzero_command_frames"]) != 0:
        failures.append("pcap contains a non-zero CMD_VEL")
    report: Dict[str, object] = {
        "schema": "washbot.protocol44.step41-acceptance-check.v1",
        "result": "PASS" if not failures else "FAIL",
        "stage": "4.1-joint-bench",
        "real_hardware": True,
        "real_motion": False,
        "record": {
            "path": str(record_path),
            "sha256": sha256_file(record_path),
            "content_sha256": record.get("content_sha256", ""),
        },
        "review": {
            "path": str(review_path),
            "sha256": sha256_file(review_path),
        },
        "pcap": pcap,
        "required_test_cases": list(REQUIRED_TEST_CASES),
        "failures": failures,
    }
    report["content_sha256"] = content_hash(report)
    return report


def write_report(report: Dict[str, object], output: Optional[pathlib.Path]) -> None:
    rendered = json.dumps(report, indent=2, sort_keys=True) + "\n"
    print(rendered, end="")
    if output is not None:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(rendered, encoding="utf-8")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--local-self-test", action="store_true")
    mode.add_argument("--record", type=pathlib.Path)
    parser.add_argument("--review", type=pathlib.Path)
    parser.add_argument("--pcap", type=pathlib.Path, required=True)
    parser.add_argument("--software-baseline", default="local-worktree")
    parser.add_argument("--output", type=pathlib.Path)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.local_self_test:
        if args.review is not None:
            parser.error("--review cannot be used with --local-self-test")
        report = build_local_report(args.pcap, args.software_baseline)
    else:
        if args.review is None:
            parser.error("--review is required with --record")
        report = validate_reviewed_run(args.record, args.review, args.pcap)
    write_report(report, args.output)
    if report["result"] == "PASS":
        return 0
    for failure in report.get("failures", []):
        print(f"[REJECTED] {failure}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
