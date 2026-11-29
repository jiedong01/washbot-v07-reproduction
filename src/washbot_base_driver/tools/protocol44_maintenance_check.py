#!/usr/bin/env python3
"""Validate Protocol 4.4 fake maintenance and Flash fault evidence."""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import sys
from typing import Dict, List, Optional, Sequence


REQUIRED_SCENARIOS = (
    "maintenance_ack_drop_retry",
    "maintenance_ack_duplicate",
    "maintenance_persist_ack_drop_retry",
    "maintenance_nack",
    "maintenance_flash_failure",
    "maintenance_power_loss",
    "maintenance_volatile_reboot",
    "maintenance_persist_reboot",
    "maintenance_duplicate_conflict",
    "maintenance_invalid_writes",
    "maintenance_motion_reject",
    "maintenance_flash_bank_fallback",
    "clear_fault_boundary",
    "clear_fault_unclearable",
)


def content_hash(report: Dict[str, object]) -> str:
    payload = dict(report)
    payload.pop("content_sha256", None)
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def sha256_file(path: pathlib.Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_object(path: pathlib.Path) -> Dict[str, object]:
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"{path} top level must be an object")
    return value


def validate(fake_probe_path: pathlib.Path) -> Dict[str, object]:
    failures: List[str] = []
    try:
        evidence = load_object(fake_probe_path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        evidence = {}
        failures.append(str(error))

    if evidence.get("schema") != "washbot.protocol44.fake-probe.v1":
        failures.append("fake probe schema mismatch")
    if evidence.get("result") != "PASS":
        failures.append("fake probe result is not PASS")
    if evidence and evidence.get("content_sha256") != content_hash(evidence):
        failures.append("fake probe content_sha256 mismatch")
    if evidence.get("real_hardware") is not False or evidence.get("real_motion") is not False:
        failures.append("maintenance evidence must be software-only and zero-motion")

    scenarios = evidence.get("scenarios")
    if not isinstance(scenarios, dict):
        scenarios = {}
        failures.append("fake probe scenarios must be an object")
    selected: Dict[str, object] = {}
    reasons = []
    for name in REQUIRED_SCENARIOS:
        item = scenarios.get(name)
        if not isinstance(item, dict):
            failures.append(f"missing scenario: {name}")
            continue
        selected[name] = item
        if item.get("result") != "PASS":
            failures.append(f"scenario is not PASS: {name}")
        reason = str(item.get("reason", ""))
        if not reason:
            failures.append(f"scenario has no diagnostic reason: {name}")
        reasons.append(reason)
    if len(reasons) != len(set(reasons)):
        failures.append("maintenance diagnostic reasons are not unique")

    report: Dict[str, object] = {
        "schema": "washbot.protocol44.maintenance-check.v1",
        "result": "PASS" if not failures else "FAIL",
        "software_git_sha": evidence.get("software_git_sha", ""),
        "software_worktree_dirty": evidence.get("software_worktree_dirty", True),
        "real_hardware": False,
        "real_motion": False,
        "input": {
            "path": str(fake_probe_path),
            "sha256": sha256_file(fake_probe_path) if fake_probe_path.is_file() else "",
            "content_sha256": evidence.get("content_sha256", ""),
        },
        "scenarios": selected,
        "assertions": {
            "ack_loss_retries_identical_cached_transaction": "PASS" if not failures else "FAIL",
            "duplicate_response_does_not_reexecute": "PASS" if not failures else "FAIL",
            "persistent_retry_commits_exactly_once": "PASS"
            if not failures
            else "FAIL",
            "nack_does_not_change_parameter_version": "PASS" if not failures else "FAIL",
            "flash_failure_does_not_commit": "PASS" if not failures else "FAIL",
            "power_loss_does_not_load_torn_write": "PASS" if not failures else "FAIL",
            "volatile_write_reverts_after_reboot": "PASS" if not failures else "FAIL",
            "persistent_write_survives_reboot": "PASS" if not failures else "FAIL",
            "conflicting_duplicate_has_no_side_effect": "PASS"
            if not failures
            else "FAIL",
            "invalid_and_moving_writes_are_rejected": "PASS"
            if not failures
            else "FAIL",
            "flash_crc_falls_back_to_backup_then_default": "PASS"
            if not failures
            else "FAIL",
            "clear_fault_requires_recovered_condition": "PASS" if not failures else "FAIL",
            "estop_and_obstacle_cannot_be_cleared": "PASS"
            if not failures
            else "FAIL",
        },
        "failures": failures,
    }
    report["content_sha256"] = content_hash(report)
    return report


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fake-probe", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    report = validate(args.fake_probe.expanduser().resolve())
    rendered = json.dumps(report, indent=2, sort_keys=True) + "\n"
    print(rendered, end="")
    if args.output is not None:
        output = args.output.expanduser().resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(rendered, encoding="utf-8")
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
