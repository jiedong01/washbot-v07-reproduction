#!/usr/bin/env python3
"""Validate a human-reviewed Protocol 4.3-B real-motion acceptance file.

The supervised recorder deliberately never declares a motion PASS.  This
tool therefore validates both the immutable recorder evidence and an explicit
review file before later real-robot modes may start.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import re
import subprocess
import sys
from typing import Any, Dict, List


REQUIRED_CASES = (
    "front_stop",
    "rear_stop",
    "rotate_left_stop",
    "rotate_right_stop",
    "move_away_escape",
    "no_old_command_restore",
    "ultrasonic_timeout",
    "single_channel_fault",
)

REQUIRED_RAW_ULTRASONIC_FIELDS = (
    "distance_mm",
    "valid_mask",
    "active_mask",
    "warning_mask",
    "stop_mask",
    "hard_stop_mask",
    "fault_mask",
    "safety_state",
    "forward_limit_mm_s",
    "reverse_limit_mm_s",
    "rotation_limit_mrad_s",
)
REQUIRED_HOST_LOCK_DIAGNOSTIC_FIELDS = (
    "host_ultrasonic_stop_lock_mask",
    "host_ultrasonic_fault_lock_mask",
)
REQUIRED_DIAGNOSTIC_FIELDS = (
    "protocol_version",
    "session_ready",
    "ultrasonic_ready",
    "motion_allowed",
    "ultrasonic_state_age_s",
    "ultrasonic_valid_mask",
    "ultrasonic_active_mask",
    "ultrasonic_warning_mask",
    "ultrasonic_stop_mask",
    "ultrasonic_hard_stop_mask",
    "ultrasonic_fault_mask",
    "ultrasonic_safety_state",
    "ultrasonic_forward_limit_mm_s",
    "ultrasonic_reverse_limit_mm_s",
    "ultrasonic_rotation_limit_mrad_s",
    *REQUIRED_HOST_LOCK_DIAGNOSTIC_FIELDS,
    "ultrasonic_last_error",
    "invalid_payloads",
    "host_ultrasonic_blocked_commands",
    "obstacle_stop_active",
    "odometry_state",
    "fault_latched",
)


def sha256_file(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_json(path: pathlib.Path) -> Dict[str, Any]:
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"{path}顶层必须是JSON object")
    return value


def resolve_evidence_path(
    acceptance_path: pathlib.Path, raw_path: object
) -> pathlib.Path:
    if not isinstance(raw_path, str) or not raw_path.strip():
        return pathlib.Path("")
    path = pathlib.Path(raw_path).expanduser()
    if not path.is_absolute():
        path = acceptance_path.parent / path
    return path.resolve()


def git_is_current_or_ancestor(repository: pathlib.Path, sha: str) -> bool:
    if not re.fullmatch(r"[0-9a-fA-F]{40}", sha):
        return False
    result = subprocess.run(
        ["git", "merge-base", "--is-ancestor", sha, "HEAD"],
        cwd=repository,
        check=False,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return result.returncode == 0


def validate_acceptance(
    acceptance_path: pathlib.Path,
    repository: pathlib.Path,
) -> Dict[str, Any]:
    failures: List[str] = []
    try:
        acceptance = load_json(acceptance_path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        return {"result": "FAIL", "failures": [str(error)]}

    if acceptance.get("schema") != "washbot.protocol43b.acceptance.v1":
        failures.append("schema必须为washbot.protocol43b.acceptance.v1")
    if acceptance.get("result") != "PASS":
        failures.append("result必须由现场复核人员填写为PASS")
    if acceptance.get("real_hardware") is not True:
        failures.append("real_hardware必须为true")
    if acceptance.get("supervised_motion") is not True:
        failures.append("supervised_motion必须为true")
    if not str(acceptance.get("reviewed_by", "")).strip():
        failures.append("reviewed_by不能为空")
    if not str(acceptance.get("reviewed_at", "")).strip():
        failures.append("reviewed_at不能为空")

    cases = acceptance.get("test_cases")
    if not isinstance(cases, dict):
        failures.append("test_cases必须是object")
        cases = {}
    for name in REQUIRED_CASES:
        if cases.get(name) != "PASS":
            failures.append(f"test_cases.{name}必须为PASS")

    software_sha = str(acceptance.get("software_git_sha", ""))
    if not git_is_current_or_ancestor(repository, software_sha):
        failures.append("software_git_sha不是当前HEAD或其祖先")

    evidence_path = resolve_evidence_path(
        acceptance_path, acceptance.get("evidence_file")
    )
    expected_hash = str(acceptance.get("evidence_sha256", "")).lower()
    evidence: Dict[str, Any] = {}
    if not evidence_path.is_file():
        failures.append(f"evidence_file不存在：{evidence_path}")
    else:
        actual_hash = sha256_file(evidence_path)
        if not re.fullmatch(r"[0-9a-f]{64}", expected_hash):
            failures.append("evidence_sha256格式无效")
        elif actual_hash != expected_hash:
            failures.append("evidence_sha256与记录文件不一致")
        try:
            evidence = load_json(evidence_path)
        except (OSError, ValueError, json.JSONDecodeError) as error:
            failures.append(f"无法读取evidence：{error}")

    if evidence:
        if evidence.get("schema") != "washbot.protocol43b.supervised.v1":
            failures.append("evidence schema不是监督运动记录v1")
        if evidence.get("motion_pass_is_never_inferred_automatically") is not True:
            failures.append("evidence缺少禁止自动推断PASS标记")
        if evidence.get("result") != "SUPERVISED_RECORD_REQUIRES_REVIEW":
            failures.append("evidence result不符合只读记录器合同")
        if evidence.get("cmd_topic") != "/cmd_vel_real_test":
            failures.append("evidence cmd_topic不是/cmd_vel_real_test")
        limits = evidence.get("limits", {})
        if limits != {"linear_m_s": 0.05, "angular_rad_s": 0.1}:
            failures.append("evidence固定速度上限不匹配")
        masks = evidence.get("formal_direction_masks", {})
        if masks != {
            "forward": "0x03",
            "reverse": "0x0C",
            "rotation": "0x0F",
            "mixed": "0x0F",
        }:
            failures.append("evidence正式方向mask不匹配")
        field_contract = evidence.get("field_contract", {})
        if field_contract.get("raw_ultrasonic_fields") != list(
            REQUIRED_RAW_ULTRASONIC_FIELDS
        ):
            failures.append("evidence原始超声字段合同不匹配")
        if field_contract.get("host_lock_diagnostic_fields") != list(
            REQUIRED_HOST_LOCK_DIAGNOSTIC_FIELDS
        ):
            failures.append("evidence Host Lock字段合同不匹配")
        if field_contract.get("diagnostic_fields") != list(
            REQUIRED_DIAGNOSTIC_FIELDS
        ):
            failures.append("evidence diagnostics字段合同不匹配")
        summary = evidence.get("summary", {})
        collections = {
            "command_changes": "commands",
            "base_samples": "base_state",
            "ultrasonic_samples": "ultrasonic_state",
            "diagnostic_changes": "diagnostic_changes",
            "stop_events": "stop_events",
        }
        evidence_lists: Dict[str, List[Any]] = {}
        for summary_key, evidence_key in collections.items():
            records = evidence.get(evidence_key)
            if not isinstance(records, list):
                failures.append(f"evidence {evidence_key}必须是array")
                continue
            evidence_lists[evidence_key] = records
            if int(summary.get(summary_key, -1) or 0) != len(records):
                failures.append(f"evidence summary.{summary_key}与记录数不一致")
        for summary_key, label in (
            ("base_samples", "BASE_STATE样本"),
            ("ultrasonic_samples", "ULTRASONIC_STATE样本"),
            ("diagnostic_changes", "diagnostics样本"),
            ("stop_events", "停车事件"),
        ):
            if int(summary.get(summary_key, 0) or 0) <= 0:
                failures.append(f"evidence没有{label}")

        for index, sample in enumerate(
            evidence_lists.get("ultrasonic_state", [])
        ):
            if not isinstance(sample, dict):
                failures.append(f"evidence ultrasonic_state[{index}]不是object")
                continue
            missing = [
                key
                for key in REQUIRED_RAW_ULTRASONIC_FIELDS
                if key not in sample
            ]
            if missing:
                failures.append(
                    f"evidence ultrasonic_state[{index}]缺少原始字段："
                    f"{','.join(missing)}"
                )
            if any(
                key in sample
                for key in REQUIRED_HOST_LOCK_DIAGNOSTIC_FIELDS
            ):
                failures.append(
                    f"evidence ultrasonic_state[{index}]混入Host Lock字段"
                )

        for index, change in enumerate(
            evidence_lists.get("diagnostic_changes", [])
        ):
            values = change.get("values") if isinstance(change, dict) else None
            if not isinstance(values, dict):
                failures.append(
                    f"evidence diagnostic_changes[{index}].values不是object"
                )
                continue
            missing = [
                key
                for key in REQUIRED_DIAGNOSTIC_FIELDS
                if not str(values.get(key, "")).strip()
            ]
            if missing:
                failures.append(
                    f"evidence diagnostic_changes[{index}]缺少字段："
                    f"{','.join(missing)}"
                )

    return {
        "schema": "washbot.protocol43b.acceptance-check.v1",
        "result": "PASS" if not failures else "FAIL",
        "acceptance_file": str(acceptance_path),
        "evidence_file": str(evidence_path),
        "software_git_sha": software_sha,
        "required_cases": list(REQUIRED_CASES),
        "failures": failures,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--acceptance", type=pathlib.Path, required=True)
    parser.add_argument("--repository", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    report = validate_acceptance(
        args.acceptance.expanduser().resolve(),
        args.repository.expanduser().resolve(),
    )
    rendered = json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True)
    print(rendered)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered + "\n", encoding="utf-8")
    if report["result"] == "PASS":
        print("PROTOCOL43B_REAL_ACCEPTANCE=PASS")
        return 0
    for failure in report["failures"]:
        print(f"[拒绝] {failure}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
