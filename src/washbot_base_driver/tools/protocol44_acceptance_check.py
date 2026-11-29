#!/usr/bin/env python3
"""Aggregate and validate Protocol 4.4 step 3.1 local evidence."""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import re
import sys
from typing import Dict, List, Optional, Sequence, Tuple


REQUIRED_FAKE_SCENARIOS = (
    "crc_error",
    "wrong_version",
    "wrong_session",
    "sequence_duplicate_old_wrap",
    "new_session_requires_stop",
    "watchdog_and_hard_timeout",
    "upper_restart",
    "lower_restart",
    "ultrasonic_warning",
    "ultrasonic_hard_stop",
    "ultrasonic_active_fault",
    "ultrasonic_recovery",
    "maintenance_ack_drop_retry",
    "maintenance_ack_duplicate",
    "maintenance_nack",
    "maintenance_flash_failure",
    "maintenance_power_loss",
    "clear_fault_boundary",
    "unique_diagnostic_reasons",
)

REQUIRED_PROXY_SCENARIOS = (
    "packet_loss",
    "packet_delay",
    "packet_duplicate",
    "packet_reorder",
    "crc_corruption",
    "wrong_version",
    "wrong_session",
)

REQUIRED_COVERAGE = (
    "wire_version_crc",
    "independent_sequence_and_wrap",
    "session_takeover_and_retirement",
    "boot_change_recovery",
    "control_modes",
    "ros_watchdog",
    "lower_valid_ms_watchdog",
    "communication_hard_timeout",
    "warning_speed_limit",
    "hard_stop",
    "active_mask_and_fault",
    "advanced_recovery",
    "set_param",
    "param_report",
    "clear_fault",
    "maintenance_idempotence",
    "flash_persistence",
    "diagnostics",
    "network_loss_delay_reorder",
    "base_command_chain",
    "product_evidence",
    "physical_estop_interlock",
)


def sha256_file(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def resolve_tool_path(directory: pathlib.Path, source_name: str) -> pathlib.Path:
    source_path = directory / source_name
    installed_path = directory / pathlib.Path(source_name).stem
    return source_path if source_path.is_file() else installed_path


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


def validate_input(
    path: pathlib.Path,
    expected_schema: str,
    failures: List[str],
) -> Dict[str, object]:
    try:
        value = load_object(path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        failures.append(str(error))
        return {}
    if value.get("schema") != expected_schema:
        failures.append(f"{path.name}: schema mismatch")
    if value.get("result") != "PASS":
        failures.append(f"{path.name}: result is not PASS")
    if value.get("content_sha256") != content_hash(value):
        failures.append(f"{path.name}: content_sha256 mismatch")
    if value.get("real_hardware") is not False or value.get("real_motion") is not False:
        failures.append(f"{path.name}: evidence is not software-only zero-motion")
    return value


def validate_schema_contract(schema_path: pathlib.Path, failures: List[str]) -> None:
    try:
        schema = load_object(schema_path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        failures.append(str(error))
        return
    if schema.get("$schema") != "https://json-schema.org/draft/2020-12/schema":
        failures.append("acceptance schema must use JSON Schema draft 2020-12")
    required = schema.get("required")
    if not isinstance(required, list) or "content_sha256" not in required:
        failures.append("acceptance schema does not require content_sha256")
    properties = schema.get("properties")
    if not isinstance(properties, dict) or len(properties) < 10:
        failures.append("acceptance schema property contract is incomplete")


def validate_scenarios(
    evidence: Dict[str, object],
    names: Sequence[str],
    source: str,
    failures: List[str],
) -> Tuple[List[str], int]:
    scenarios = evidence.get("scenarios")
    if not isinstance(scenarios, dict):
        failures.append(f"{source}: scenarios must be an object")
        return [], 0
    reasons = []
    passed = 0
    for name in names:
        item = scenarios.get(name)
        if not isinstance(item, dict):
            failures.append(f"{source}: missing scenario {name}")
            continue
        result = item.get("result") if source == "fake" else (
            "PASS" if item.get("pass") is True else "FAIL"
        )
        if result != "PASS":
            failures.append(f"{source}: scenario {name} is not PASS")
        reason = str(item.get("reason", ""))
        if not reason:
            failures.append(f"{source}: scenario {name} has no reason")
        if result == "PASS" and reason:
            passed += 1
        reasons.append(f"{source}:{reason}")
    return reasons, passed


def validate(
    fake_path: pathlib.Path,
    proxy_path: pathlib.Path,
    maintenance_path: pathlib.Path,
    schema_path: pathlib.Path,
) -> Dict[str, object]:
    failures: List[str] = []
    fake = validate_input(
        fake_path, "washbot.protocol44.fake-probe.v1", failures
    )
    proxy = validate_input(
        proxy_path, "washbot.protocol44.network-fault-proxy.v1", failures
    )
    maintenance = validate_input(
        maintenance_path, "washbot.protocol44.maintenance-check.v1", failures
    )
    validate_schema_contract(schema_path, failures)

    identities = {
        str(item.get("software_git_sha", ""))
        for item in (fake, proxy, maintenance)
        if item
    }
    if len(identities) != 1 or not identities or not re.fullmatch(
        r"[0-9a-fA-F]{40}", next(iter(identities), "")
    ):
        failures.append("input software_git_sha values are invalid or inconsistent")
    dirty_values = {
        item.get("software_worktree_dirty")
        for item in (fake, proxy, maintenance)
        if item
    }
    if dirty_values != {True}:
        failures.append("local step 3.1 evidence must record the dirty source snapshot")

    fake_reasons, fake_passed = validate_scenarios(
        fake, REQUIRED_FAKE_SCENARIOS, "fake", failures
    )
    proxy_reasons, proxy_passed = validate_scenarios(
        proxy, REQUIRED_PROXY_SCENARIOS, "proxy", failures
    )
    reasons = fake_reasons + proxy_reasons
    diagnostic_reasons_unique = len(reasons) == len(set(reasons))
    if not diagnostic_reasons_unique:
        failures.append("scenario diagnostic reasons are not unique")

    coverage = fake.get("requirement_coverage")
    if not isinstance(coverage, dict):
        coverage = {}
        failures.append("fake requirement_coverage must be an object")
    for name in REQUIRED_COVERAGE:
        tests = coverage.get(name)
        if not isinstance(tests, list) or not tests or not all(
            isinstance(item, str) and item for item in tests
        ):
            failures.append(f"requirement coverage missing automated test: {name}")

    if proxy.get("network_configuration_modified") is not False:
        failures.append("network proxy must not modify system network configuration")
    if proxy.get("loopback_only") is not True:
        failures.append("step 3.1 proxy evidence must be loopback-only")
    pcap = proxy.get("pcap")
    if not isinstance(pcap, dict) or pcap.get("present") is not True:
        failures.append("proxy evidence must contain pcap metadata")
    else:
        pcap_path = pathlib.Path(str(pcap.get("path", "")))
        if not pcap_path.is_file():
            failures.append("proxy pcap file does not exist")
        elif pcap.get("sha256") != sha256_file(pcap_path):
            failures.append("proxy pcap sha256 mismatch")
        if pcap.get("link_type") != "DLT_USER0":
            failures.append("proxy pcap link type must be DLT_USER0")

    tools_directory = pathlib.Path(__file__).resolve().parent
    source_paths = {
        "fake_mcu_protocol4.py": resolve_tool_path(
            tools_directory, "fake_mcu_protocol4.py"
        ),
        "protocol44_fake_probe.py": resolve_tool_path(
            tools_directory, "protocol44_fake_probe.py"
        ),
        "protocol44_network_fault_proxy.py": resolve_tool_path(
            tools_directory, "protocol44_network_fault_proxy.py"
        ),
        "protocol44_maintenance_check.py": resolve_tool_path(
            tools_directory, "protocol44_maintenance_check.py"
        ),
        "protocol44_acceptance_check.py": resolve_tool_path(
            tools_directory, "protocol44_acceptance_check.py"
        ),
        "protocol44_step31_acceptance_schema.json": schema_path,
    }
    source_hashes = {
        name: sha256_file(path) if path.is_file() else ""
        for name, path in source_paths.items()
    }
    if any(not value for value in source_hashes.values()):
        failures.append("one or more step 3.1 source files are missing")

    inputs = {
        "fake_probe": {
            "path": str(fake_path),
            "sha256": sha256_file(fake_path) if fake_path.is_file() else "",
            "content_sha256": fake.get("content_sha256", ""),
        },
        "network_proxy": {
            "path": str(proxy_path),
            "sha256": sha256_file(proxy_path) if proxy_path.is_file() else "",
            "content_sha256": proxy.get("content_sha256", ""),
        },
        "maintenance_check": {
            "path": str(maintenance_path),
            "sha256": sha256_file(maintenance_path) if maintenance_path.is_file() else "",
            "content_sha256": maintenance.get("content_sha256", ""),
        },
        "json_schema": {
            "path": str(schema_path),
            "sha256": sha256_file(schema_path) if schema_path.is_file() else "",
        },
    }
    total = len(REQUIRED_FAKE_SCENARIOS) + len(REQUIRED_PROXY_SCENARIOS)
    passed = fake_passed + proxy_passed
    report: Dict[str, object] = {
        "schema": "washbot.protocol44.step31-acceptance.v1",
        "result": "PASS" if not failures else "FAIL",
        "stage": "3.1",
        "software_git_sha": next(iter(identities), ""),
        "software_worktree_dirty": True,
        "real_hardware": False,
        "real_motion": False,
        "network_configuration_modified": False,
        "inputs": inputs,
        "scenario_summary": {
            "total": total,
            "passed": passed,
            "failed": total - passed,
            "diagnostic_reasons_unique": diagnostic_reasons_unique,
        },
        "requirement_coverage": coverage,
        "automated_test_targets": [
            "test_protocol44_fake_mcu.py",
            "test_protocol4",
            "test_protocol44_session",
            "test_protocol44_control_mode",
            "test_protocol44_maintenance",
            "test_protocol44_prerequisite",
        ],
        "pcap": pcap if isinstance(pcap, dict) else {},
        "deployment_locks": {
            "protocol44_real_motion_allowed": False,
            "final_motion_chain_ready": False,
            "motion_gate_output_enabled": False,
            "base_driver_cmd_vel_final_connected": False,
        },
        "source_sha256": source_hashes,
        "failures": failures,
    }
    report["content_sha256"] = content_hash(report)
    return report


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fake-probe", type=pathlib.Path, required=True)
    parser.add_argument("--network-proxy", type=pathlib.Path, required=True)
    parser.add_argument("--maintenance", type=pathlib.Path, required=True)
    parser.add_argument("--schema-file", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    report = validate(
        args.fake_probe.expanduser().resolve(),
        args.network_proxy.expanduser().resolve(),
        args.maintenance.expanduser().resolve(),
        args.schema_file.expanduser().resolve(),
    )
    rendered = json.dumps(report, indent=2, sort_keys=True) + "\n"
    print(rendered, end="")
    if args.output is not None:
        output = args.output.expanduser().resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(rendered, encoding="utf-8")
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
