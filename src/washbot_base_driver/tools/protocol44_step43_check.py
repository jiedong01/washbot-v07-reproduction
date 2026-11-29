#!/usr/bin/env python3
"""Create local step 4.3 evidence or validate a signed bench review."""

from __future__ import annotations

import argparse
import hashlib
import importlib.machinery
import importlib.util
import json
import pathlib
import sys
from typing import Dict, List, Optional, Sequence


REVIEW_SCHEMA = "washbot.protocol44.step43-review.v1"
RECORD_SCHEMA = "washbot.protocol44.step43-maintenance-record.v1"
REQUIRED_FAKE_SCENARIOS = (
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
REQUIRED_CASES = (
    "full_parameter_snapshot",
    "volatile_write_readback",
    "volatile_reboot_restore",
    "persistent_write_reboot",
    "invalid_parameter_nack",
    "out_of_range_nack",
    "moving_write_nack",
    "ack_loss_identical_retry",
    "duplicate_transaction_single_write",
    "duplicate_conflict_nack",
    "power_loss_no_torn_commit",
    "flash_write_failure_no_change",
    "primary_crc_fallback",
    "all_banks_invalid_default_fallback",
    "clear_active_recoverable_nack",
    "clear_recovered_fault_ack",
    "clear_estop_nack",
    "clear_obstacle_nack",
    "known_good_restore",
)
REQUIRED_ARTIFACT_KINDS = (
    "wire_capture",
    "lower_flash_log",
    "power_cycle_log",
    "fault_injection_log",
    "parameter_snapshot",
)
REQUIRED_SIGNOFF_ROLES = (
    "upper_computer",
    "lower_controller",
    "hardware_safety",
    "test",
)
REQUIRED_PARAM_IDS = tuple(
    [f"0x{value:04X}" for value in range(0x0001, 0x000B)]
    + [f"0x{value:04X}" for value in range(0x0010, 0x001B)]
)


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
    directory = pathlib.Path(__file__).resolve().parent
    path = directory / f"{name}.py"
    if not path.is_file():
        path = directory / name
    loader = importlib.machinery.SourceFileLoader(
        f"protocol44_step43_{name}", str(path)
    )
    specification = importlib.util.spec_from_loader(loader.name, loader)
    if specification is None or specification.loader is None:
        raise RuntimeError(f"cannot load {path}")
    module = importlib.util.module_from_spec(specification)
    sys.modules[specification.name] = module
    specification.loader.exec_module(module)
    return module


def build_local_report(software_baseline: str) -> Dict[str, object]:
    probe = load_tool("protocol44_fake_probe")
    all_scenarios = probe.run_scenarios()
    scenarios = {
        name: all_scenarios.get(
            name,
            {"result": "MISSING", "reason": "missing_required_scenario"},
        )
        for name in REQUIRED_FAKE_SCENARIOS
    }
    passed = all(item.get("result") == "PASS" for item in scenarios.values())
    report: Dict[str, object] = {
        "schema": "washbot.protocol44.step43-local-evidence.v1",
        "result": "PASS" if passed else "FAIL",
        "stage": "4.3-local-development",
        "software_baseline": software_baseline,
        "real_hardware": False,
        "real_motion": False,
        "real_power_cycle": False,
        "writes_to_physical_flash": 0,
        "real_maintenance_acceptance": "NOT_TESTED",
        "real_flash_acceptance": "NOT_TESTED",
        "real_fault_clearance_acceptance": "NOT_TESTED",
        "fake_scenarios": scenarios,
        "assertions": {
            "volatile_write_reverts_after_reboot": scenarios[
                "maintenance_volatile_reboot"
            ]["result"],
            "persistent_write_survives_reboot": scenarios[
                "maintenance_persist_reboot"
            ]["result"],
            "identical_retry_is_idempotent": scenarios[
                "maintenance_persist_ack_drop_retry"
            ]["result"],
            "conflicting_duplicate_is_rejected": scenarios[
                "maintenance_duplicate_conflict"
            ]["result"],
            "invalid_and_moving_writes_are_rejected": "PASS"
            if scenarios["maintenance_invalid_writes"]["result"] == "PASS"
            and scenarios["maintenance_motion_reject"]["result"] == "PASS"
            else "FAIL",
            "power_loss_and_flash_failure_do_not_commit": "PASS"
            if scenarios["maintenance_power_loss"]["result"] == "PASS"
            and scenarios["maintenance_flash_failure"]["result"] == "PASS"
            else "FAIL",
            "crc_fallback_uses_backup_then_defaults": scenarios[
                "maintenance_flash_bank_fallback"
            ]["result"],
            "unclearable_conditions_remain_active": scenarios[
                "clear_fault_unclearable"
            ]["result"],
        },
        "deployment_locks": {
            "final_motion_chain_ready": False,
            "motion_gate_output_enabled": False,
            "automated_maintenance_writes_enabled": False,
            "software_power_control_enabled": False,
        },
        "limitations": [
            "fake Flash banks are not physical nonvolatile memory",
            "no real power was removed and no physical write count was measured",
            "does not satisfy the real step 4.3 bench acceptance criteria",
        ],
    }
    report["content_sha256"] = content_hash(report)
    return report


def resolve_path(review_path: pathlib.Path, raw_path: object) -> pathlib.Path:
    if not isinstance(raw_path, str) or not raw_path.strip():
        return pathlib.Path("")
    path = pathlib.Path(raw_path).expanduser()
    if not path.is_absolute():
        path = review_path.parent / path
    return path.resolve()


def nonnegative_int(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def positive_int(value: object) -> bool:
    return nonnegative_int(value) and value > 0


def next_version(value: int) -> int:
    return 1 if value == 0xFFFFFFFF else value + 1


def validate_snapshot(
    name: str, value: object, failures: List[str]
) -> Optional[Dict[str, object]]:
    if not isinstance(value, dict):
        failures.append(f"parameter_snapshots.{name} must be an object")
        return None
    if not positive_int(value.get("parameter_version")):
        failures.append(
            f"parameter_snapshots.{name}.parameter_version must be positive"
        )
    if value.get("source") not in ("DEFAULT", "RAM", "FLASH"):
        failures.append(f"parameter_snapshots.{name}.source is invalid")
    parameters = value.get("parameters")
    if not isinstance(parameters, dict):
        failures.append(f"parameter_snapshots.{name}.parameters must be an object")
        return value
    missing = sorted(set(REQUIRED_PARAM_IDS) - set(parameters))
    extra = sorted(set(parameters) - set(REQUIRED_PARAM_IDS))
    if missing:
        failures.append(
            f"parameter_snapshots.{name} missing parameters: {', '.join(missing)}"
        )
    if extra:
        failures.append(
            f"parameter_snapshots.{name} has unknown parameters: {', '.join(extra)}"
        )
    for param_id in REQUIRED_PARAM_IDS:
        if not nonnegative_int(parameters.get(param_id)):
            failures.append(
                f"parameter_snapshots.{name}.{param_id} must be uint32"
            )
    return value


def require_no_change(case: Dict[str, object], name: str, failures: List[str]) -> None:
    pairs = (
        ("value_before", "value_after"),
        ("parameter_version_before", "parameter_version_after"),
        ("committed_write_count_before", "committed_write_count_after"),
    )
    for before, after in pairs:
        if case.get(before) != case.get(after):
            failures.append(f"operations.{name} changed {after}")


def validate_operation_semantics(
    operations: Dict[str, Dict[str, object]], failures: List[str]
) -> None:
    for name in REQUIRED_CASES:
        case = operations.get(name)
        if case is None:
            continue
        if case.get("result") != "PASS":
            failures.append(f"operations.{name}.result must be PASS")
        if case.get("request_type") not in (
            "GET_PARAM",
            "SET_PARAM",
            "CLEAR_FAULT",
            "FLASH_BOOT",
        ):
            failures.append(f"operations.{name}.request_type is invalid")
        for field in (
            "transaction_id",
            "result_code",
            "error_code",
            "value_before",
            "value_after",
            "value_after_reboot",
            "parameter_version_before",
            "parameter_version_after",
            "parameter_version_after_reboot",
            "committed_write_count_before",
            "committed_write_count_after",
        ):
            if not nonnegative_int(case.get(field)):
                failures.append(f"operations.{name}.{field} must be recorded")
        if case.get("request_type") != "FLASH_BOOT" and not positive_int(
            case.get("transaction_id")
        ):
            failures.append(f"operations.{name}.transaction_id must be nonzero")
        if case.get("source_after_reboot") not in (
            "DEFAULT",
            "RAM",
            "FLASH",
            "NOT_APPLICABLE",
        ):
            failures.append(f"operations.{name}.source_after_reboot is invalid")
        if not isinstance(case.get("persisted_after_reboot"), bool):
            failures.append(
                f"operations.{name}.persisted_after_reboot must be boolean"
            )
        if not isinstance(case.get("fault_bit_after"), bool):
            failures.append(f"operations.{name}.fault_bit_after must be boolean")

    if any(name not in operations for name in REQUIRED_CASES):
        return

    case = operations["volatile_write_readback"]
    if case["response"] != "ACK" or case["value_after"] == case["value_before"]:
        failures.append("volatile write must ACK and change the runtime value")
    if case["parameter_version_after"] != next_version(
        case["parameter_version_before"]
    ):
        failures.append("volatile write must increment parameter_version once")
    if case["committed_write_count_after"] != case[
        "committed_write_count_before"
    ]:
        failures.append("volatile write must not commit Flash")

    case = operations["volatile_reboot_restore"]
    if case["value_after_reboot"] != case["value_before"]:
        failures.append("volatile value did not revert after reboot")
    if case["source_after_reboot"] not in ("DEFAULT", "FLASH"):
        failures.append("volatile reboot source must be DEFAULT or FLASH")

    case = operations["persistent_write_reboot"]
    if (
        case["response"] != "ACK"
        or case["value_after"] == case["value_before"]
        or case["value_after_reboot"] != case["value_after"]
        or case["source_after_reboot"] != "FLASH"
        or case["persisted_after_reboot"] is not True
    ):
        failures.append("persistent write/readback/reboot contract is incomplete")
    if case["parameter_version_after"] != next_version(
        case["parameter_version_before"]
    ):
        failures.append("persistent write must increment parameter_version once")
    if case["committed_write_count_after"] != (
        case["committed_write_count_before"] + 1
    ):
        failures.append("persistent write must commit exactly once")

    expected_nacks = {
        "invalid_parameter_nack": 0x0003,
        "out_of_range_nack": 0x0005,
        "moving_write_nack": 0x0007,
        "duplicate_conflict_nack": 0x000D,
    }
    for name, error_code in expected_nacks.items():
        case = operations[name]
        if case["response"] != "NACK" or case["error_code"] != error_code:
            failures.append(f"operations.{name} has wrong NACK/error_code")
        require_no_change(case, name, failures)

    for name in (
        "ack_loss_identical_retry",
        "duplicate_transaction_single_write",
    ):
        case = operations[name]
        if case["response"] != "ACK":
            failures.append(f"operations.{name} must end with ACK")
        if case["committed_write_count_after"] != (
            case["committed_write_count_before"] + 1
        ):
            failures.append(f"operations.{name} must commit exactly once")
        if case["parameter_version_after"] != next_version(
            case["parameter_version_before"]
        ):
            failures.append(f"operations.{name} must increment version once")

    case = operations["power_loss_no_torn_commit"]
    if (
        case["response"] != "TIMEOUT"
        or case["value_after_reboot"] != case["value_before"]
        or case["parameter_version_after_reboot"]
        != case["parameter_version_before"]
        or case["committed_write_count_after"]
        != case["committed_write_count_before"]
    ):
        failures.append("power-loss operation loaded a torn or partial write")

    case = operations["flash_write_failure_no_change"]
    if (
        case["response"] != "NACK"
        or case["result_code"] != 0x03
        or case["error_code"] != 0x000B
    ):
        failures.append("Flash failure must be FAILED_NO_CHANGE/0x000B")
    require_no_change(case, "flash_write_failure_no_change", failures)

    case = operations["primary_crc_fallback"]
    if (
        case["response"] != "BOOT"
        or case["source_after_reboot"] != "FLASH"
        or case["value_after_reboot"] != case.get("expected_fallback_value")
    ):
        failures.append("single-bank CRC failure did not load the backup bank")

    case = operations["all_banks_invalid_default_fallback"]
    if (
        case["response"] != "BOOT"
        or case["source_after_reboot"] != "DEFAULT"
        or case["value_after_reboot"] != case.get("expected_default_value")
    ):
        failures.append("invalid Flash banks did not load signed defaults")

    clear_nacks = (
        "clear_active_recoverable_nack",
        "clear_estop_nack",
        "clear_obstacle_nack",
    )
    for name in clear_nacks:
        case = operations[name]
        if (
            case["response"] != "NACK"
            or case["error_code"] != 0x0008
            or case["fault_bit_after"] is not True
        ):
            failures.append(f"operations.{name} cleared an active condition")
    case = operations["clear_recovered_fault_ack"]
    if (
        case["response"] != "ACK"
        or case["error_code"] != 0
        or case["fault_bit_after"] is not False
    ):
        failures.append("recovered clearable fault did not clear after ACK")

    case = operations["known_good_restore"]
    if (
        case["response"] != "ACK"
        or case["value_after_reboot"] != case.get("expected_known_good_value")
        or case["source_after_reboot"] != "FLASH"
        or case["persisted_after_reboot"] is not True
    ):
        failures.append("known-good parameters were not restored and persisted")


def validate_record_entry(
    review_path: pathlib.Path,
    entry: object,
    review: Dict[str, object],
    failures: List[str],
) -> None:
    if not isinstance(entry, dict):
        failures.append("maintenance record entry must be an object")
        return
    path = resolve_path(review_path, entry.get("path"))
    if not path.is_file():
        failures.append(f"maintenance record does not exist: {path}")
        return
    if entry.get("sha256") != sha256_file(path):
        failures.append(f"maintenance record sha256 mismatch: {path}")
    try:
        record = load_object(path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        failures.append(str(error))
        return
    if record.get("schema") != RECORD_SCHEMA:
        failures.append(f"maintenance record schema mismatch: {path}")
    if record.get("result") != "SUPERVISED_RECORD_REQUIRES_REVIEW":
        failures.append(f"maintenance record result is unsafe: {path}")
    for field, expected in (
        ("maintenance_pass_is_never_inferred_automatically", True),
        ("read_only_recorder", True),
        ("publishes_velocity", False),
        ("invokes_maintenance_services", False),
        ("controls_power", False),
    ):
        if record.get(field) is not expected:
            failures.append(f"maintenance record {field} mismatch: {path}")
    if record.get("content_sha256") != content_hash(record):
        failures.append(f"maintenance record content_sha256 mismatch: {path}")
    metadata = record.get("metadata")
    if not isinstance(metadata, dict):
        failures.append(f"maintenance record metadata missing: {path}")
        return
    for field, expected in (
        ("real_hardware", True),
        ("real_motion", False),
        ("supervised", True),
    ):
        if metadata.get(field) is not expected:
            failures.append(f"maintenance record metadata.{field} mismatch")
    for field in (
        "campaign_id",
        "hardware_id",
        "lower_firmware_id",
        "software_baseline",
    ):
        if metadata.get(field) != review.get(field):
            failures.append(f"maintenance record metadata.{field} mismatch")
    if not str(metadata.get("operator", "")).strip():
        failures.append("maintenance record operator is missing")
    summary = record.get("summary")
    if not isinstance(summary, dict):
        failures.append(f"maintenance record summary missing: {path}")
        return
    for field in ("maintenance_transitions", "base_samples"):
        if not positive_int(summary.get(field)):
            failures.append(f"maintenance record summary.{field} must be positive")
    boot_ids = summary.get("boot_ids")
    if not isinstance(boot_ids, list) or len(set(boot_ids)) < 2:
        failures.append("maintenance record must contain at least two boot_ids")
    if summary.get("nonzero_actual_velocity_samples") != 0:
        failures.append("maintenance record contains nonzero actual velocity")


def validate_artifacts(
    review_path: pathlib.Path, artifacts: object, failures: List[str]
) -> None:
    if not isinstance(artifacts, list):
        failures.append("evidence.artifacts must be an array")
        return
    kinds = set()
    for index, entry in enumerate(artifacts):
        if not isinstance(entry, dict):
            failures.append(f"evidence.artifacts[{index}] must be an object")
            continue
        kind = entry.get("kind")
        if kind not in REQUIRED_ARTIFACT_KINDS:
            failures.append(f"evidence.artifacts[{index}].kind is invalid")
        else:
            kinds.add(kind)
        path = resolve_path(review_path, entry.get("path"))
        if not path.is_file():
            failures.append(f"artifact does not exist: {path}")
        elif entry.get("sha256") != sha256_file(path):
            failures.append(f"artifact sha256 mismatch: {path}")
    missing = sorted(set(REQUIRED_ARTIFACT_KINDS) - kinds)
    if missing:
        failures.append(f"required artifact kinds missing: {', '.join(missing)}")


def validate_review(review_path: pathlib.Path) -> Dict[str, object]:
    failures: List[str] = []
    try:
        review = load_object(review_path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        return {"result": "FAIL", "failures": [str(error)]}
    if review.get("schema") != REVIEW_SCHEMA:
        failures.append("review schema mismatch")
    if review.get("result") != "PASS":
        failures.append("review result must be PASS")
    for field, expected in (
        ("real_hardware", True),
        ("real_motion", False),
        ("supervised", True),
        ("real_power_cycle", True),
        ("software_controls_power", False),
    ):
        if review.get(field) is not expected:
            failures.append(f"review {field} must be {str(expected).lower()}")
    for field in (
        "campaign_id",
        "reviewed_at",
        "software_baseline",
        "hardware_id",
        "lower_firmware_id",
    ):
        if not str(review.get(field, "")).strip():
            failures.append(f"review {field} must be recorded")

    prerequisites = review.get("prerequisites")
    if not isinstance(prerequisites, dict):
        failures.append("review prerequisites must be an object")
        prerequisites = {}
    for name in (
        "step41_real",
        "step42_real",
        "physical_estop",
        "known_good_snapshot_approved",
    ):
        if prerequisites.get(name) != "PASS":
            failures.append(f"review prerequisites.{name} must be PASS")

    snapshots = review.get("parameter_snapshots")
    if not isinstance(snapshots, dict):
        failures.append("review parameter_snapshots must be an object")
        snapshots = {}
    snapshot_values = {
        name: validate_snapshot(name, snapshots.get(name), failures)
        for name in ("before", "known_good", "final")
    }
    known_good = snapshot_values.get("known_good")
    final = snapshot_values.get("final")
    if known_good is not None and final is not None:
        if final.get("source") != "FLASH":
            failures.append("final parameter snapshot must come from FLASH")
        if final.get("parameters") != known_good.get("parameters"):
            failures.append("final parameters do not match the known-good snapshot")

    raw_operations = review.get("operations")
    operations: Dict[str, Dict[str, object]] = {}
    if not isinstance(raw_operations, list):
        failures.append("review operations must be an array")
    else:
        for index, case in enumerate(raw_operations):
            if not isinstance(case, dict):
                failures.append(f"operations[{index}] must be an object")
                continue
            name = case.get("case_id")
            if name not in REQUIRED_CASES:
                failures.append(f"operations[{index}].case_id is invalid")
            elif name in operations:
                failures.append(f"operations.{name} is duplicated")
            else:
                operations[name] = case
    missing_cases = sorted(set(REQUIRED_CASES) - set(operations))
    if missing_cases:
        failures.append(f"required operations missing: {', '.join(missing_cases)}")
    validate_operation_semantics(operations, failures)

    flash = review.get("flash")
    if not isinstance(flash, dict):
        failures.append("review flash must be an object")
        flash = {}
    for field, expected in (
        ("crc_checked", True),
        ("commit_marker_checked", True),
        ("dual_bank_confirmed", True),
        ("power_removed_by_hardware_operator", True),
        ("known_good_restored", True),
    ):
        if flash.get(field) is not expected:
            failures.append(f"review flash.{field} must be true")
    for field in (
        "structure_version",
        "committed_write_count_before",
        "committed_write_count_after",
        "approved_write_budget",
    ):
        if not nonnegative_int(flash.get(field)):
            failures.append(f"review flash.{field} must be recorded")
    if positive_int(flash.get("approved_write_budget")) and all(
        nonnegative_int(flash.get(field))
        for field in (
            "committed_write_count_before",
            "committed_write_count_after",
        )
    ):
        delta = (
            flash["committed_write_count_after"]
            - flash["committed_write_count_before"]
        )
        if delta < 0 or delta > flash["approved_write_budget"]:
            failures.append("Flash committed write count exceeds approved budget")

    evidence = review.get("evidence")
    if not isinstance(evidence, dict):
        failures.append("review evidence must be an object")
        evidence = {}
    records = evidence.get("maintenance_records")
    if not isinstance(records, list) or not records:
        failures.append("review requires maintenance recorder evidence")
    else:
        for entry in records:
            validate_record_entry(review_path, entry, review, failures)
    validate_artifacts(review_path, evidence.get("artifacts"), failures)

    signoff = review.get("signoff")
    if not isinstance(signoff, dict):
        failures.append("review signoff must be an object")
        signoff = {}
    for role in REQUIRED_SIGNOFF_ROLES:
        value = signoff.get(role)
        if not isinstance(value, dict):
            failures.append(f"review signoff.{role} must be an object")
        elif value.get("status") != "SIGNED" or not str(
            value.get("reviewed_by", "")
        ).strip():
            failures.append(f"review signoff.{role} is incomplete")

    report: Dict[str, object] = {
        "schema": "washbot.protocol44.step43-acceptance-check.v1",
        "result": "PASS" if not failures else "FAIL",
        "stage": "4.3-real-maintenance-bench",
        "real_hardware": True,
        "real_motion": False,
        "real_power_cycle": True,
        "review": {
            "path": str(review_path),
            "sha256": sha256_file(review_path),
        },
        "required_cases": list(REQUIRED_CASES),
        "required_parameter_ids": list(REQUIRED_PARAM_IDS),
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
    mode.add_argument("--review", type=pathlib.Path)
    parser.add_argument("--software-baseline", default="local-worktree")
    parser.add_argument("--output", type=pathlib.Path)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    report = (
        build_local_report(args.software_baseline)
        if args.local_self_test
        else validate_review(args.review.expanduser().resolve())
    )
    write_report(report, args.output)
    if report["result"] == "PASS":
        return 0
    for failure in report.get("failures", []):
        print(f"[REJECTED] {failure}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
