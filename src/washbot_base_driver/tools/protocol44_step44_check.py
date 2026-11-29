#!/usr/bin/env python3
"""Create local step 4.4 evidence or validate final base acceptance."""

from __future__ import annotations

import argparse
import hashlib
import importlib.machinery
import importlib.util
import json
import pathlib
import sys
from typing import Dict, List, Optional, Sequence

import yaml


LOCAL_SCHEMA = "washbot.protocol44.step44-local-evidence.v1"
REVIEW_SCHEMA = "washbot.protocol44.step44-review.v1"
RECORD_SCHEMA = "washbot.protocol44.step44-base-record.v1"
RESULT_REQUIRES_REVIEW = "SUPERVISED_RECORD_REQUIRES_REVIEW"
PREREQUISITE_SCHEMAS = {
    "step41": "washbot.protocol44.step41-acceptance-check.v1",
    "step42": "washbot.protocol44.step42-acceptance-check.v1",
    "step43": "washbot.protocol44.step43-acceptance-check.v1",
}
REQUIRED_TEST_CASES = (
    "wire_version_and_regression",
    "session_sequence_boot_echo",
    "stop_quick_stop_disable",
    "three_layer_watchdogs",
    "ultrasonic_safety_matrix",
    "parameter_version_and_rollback",
    "maintenance_transactions_and_flash",
    "fault_clearance_boundaries",
    "state_diagnostics_odometry_range",
    "unique_cmd_vel_final_chain",
    "upper_and_lower_restart",
    "loss_delay_reorder_invalid_frames",
    "multi_hour_soak_and_log_rotation",
    "physical_estop_and_interlock",
    "failure_relocks_output",
)
REQUIRED_ARTIFACT_KINDS = (
    "topic_graph",
    "wire_capture",
    "ros_record",
    "diagnostic_log",
    "soak_log",
    "resource_usage_log",
    "restart_fault_log",
    "estop_interlock_record",
    "command_source_inventory",
    "configuration_snapshot",
)
REQUIRED_SIGNOFF_ROLES = (
    "upper_software",
    "lower_firmware",
    "hardware_safety",
    "field_test",
)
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
)


def sha256_file(path: pathlib.Path) -> str:
    """Return a streaming file hash."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def content_hash(report: Dict[str, object]) -> str:
    """Hash semantic JSON content independent of formatting."""
    payload = dict(report)
    payload.pop("content_sha256", None)
    encoded = json.dumps(
        payload, sort_keys=True, separators=(",", ":")
    ).encode()
    return hashlib.sha256(encoded).hexdigest()


def load_object(path: pathlib.Path) -> Dict[str, object]:
    """Load one JSON object."""
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"{path} top level must be an object")
    return value


def load_yaml_parameters(path: pathlib.Path, node: str) -> Dict[str, object]:
    """Load one ROS parameter block."""
    value = yaml.safe_load(path.read_text(encoding="utf-8"))
    return value[node]["ros__parameters"]


def load_tool(name: str):
    """Load a source or extensionless installed Protocol 4.4 tool."""
    directory = pathlib.Path(__file__).resolve().parent
    path = directory / f"{name}.py"
    if not path.is_file():
        path = directory / name
    loader = importlib.machinery.SourceFileLoader(
        f"protocol44_step44_{name}", str(path)
    )
    specification = importlib.util.spec_from_loader(loader.name, loader)
    if specification is None or specification.loader is None:
        raise RuntimeError(f"cannot load {path}")
    module = importlib.util.module_from_spec(specification)
    sys.modules[specification.name] = module
    specification.loader.exec_module(module)
    return module


def build_local_report(
    workspace: pathlib.Path, software_baseline: str
) -> Dict[str, object]:
    """Validate the locked local acceptance implementation without ROS."""
    failures: List[str] = []
    base_root = workspace / "src" / "washbot_base_driver"
    bringup_root = workspace / "src" / "washbot_bringup"
    paths = {
        "base_config": base_root / "config" / "base_driver_protocol44.yaml",
        "acceptance_config": (
            bringup_root / "config" / "protocol44_base_acceptance.yaml"
        ),
        "base_source": base_root / "src" / "base_driver_node.cpp",
        "gate_source": (
            bringup_root / "washbot_bringup" / "motion_gate_node.py"
        ),
        "acceptance_launch": (
            bringup_root
            / "launch"
            / "washbot_protocol44_base_acceptance.launch.py"
        ),
        "nav2_config": bringup_root / "config" / "nav2_params.yaml",
        "debug_script": workspace / "debug.sh",
    }
    missing = [name for name, path in paths.items() if not path.is_file()]
    if missing:
        failures.append("missing local artifacts: " + ", ".join(missing))
    try:
        base = load_yaml_parameters(paths["base_config"], "base_driver_node")
        acceptance = yaml.safe_load(
            paths["acceptance_config"].read_text(encoding="utf-8")
        )
        gate = acceptance["motion_gate"]["ros__parameters"]
        arbiter = acceptance["cmd_vel_arbiter"]["ros__parameters"]
        smoother = acceptance["velocity_smoother"]["ros__parameters"]
    except (OSError, KeyError, TypeError, yaml.YAMLError) as error:
        failures.append(f"cannot load local configuration: {error}")
        base = {}
        gate = {}
        arbiter = {}
        smoother = {}

    expected_base = {
        "protocol_version": "4.4",
        "transport": "udp",
        "cmd_topic": "/cmd_vel_final",
        "protocol44_base_acceptance_authorized": False,
        "command_send_rate": 50.0,
        "cmd_timeout_ms": 100,
        "valid_ms": 100,
    }
    for name, expected in expected_base.items():
        if base.get(name) != expected:
            failures.append(f"base config {name} must be {expected!r}")
    expected_gate = {
        "output_topic": "/cmd_vel_final",
        "output_enabled": False,
        "protocol44_base_acceptance_authorized": False,
        "selected_topic": "/cmd_vel_selected",
        "collision_safe_topic": "/cmd_vel_collision_safe",
    }
    for name, expected in expected_gate.items():
        if gate.get(name) != expected:
            failures.append(f"acceptance gate {name} must be {expected!r}")
    if gate.get("max_linear_x", 1.0) > 0.10:
        failures.append("acceptance linear speed limit exceeds 0.10 m/s")
    if gate.get("max_angular_z", 1.0) > 0.20:
        failures.append("acceptance angular speed limit exceeds 0.20 rad/s")
    if arbiter.get("teleop_topic") != "/protocol44/base_acceptance/teleop":
        failures.append("controlled acceptance input topic mismatch")
    for name in ("nav_topic", "task_topic"):
        if not str(arbiter.get(name, "")).startswith(
            "/protocol44/base_acceptance/disabled_"
        ):
            failures.append(f"arbiter {name} is not isolated")
    if smoother.get("max_velocity") != [0.10, 0.0, 0.20]:
        failures.append("acceptance smoother velocity limits mismatch")

    sources = {}
    for name in ("base_source", "gate_source", "acceptance_launch"):
        try:
            sources[name] = paths[name].read_text(encoding="utf-8")
        except OSError:
            sources[name] = ""
    for name in ("base_source", "gate_source"):
        if "protocol44_base_acceptance_authorized" not in sources[name]:
            failures.append(f"{name} lacks the independent acceptance lock")
    launch = sources["acceptance_launch"]
    for contract in (
        '"output_enabled": True',
        '"protocol44_base_acceptance_authorized": True',
        "validate_prerequisite_acceptance",
        '"connect_navigation", default_value="false"',
        'executable="protocol44_base_acceptance_recorder"',
    ):
        if contract not in launch:
            failures.append(f"acceptance launch contract missing: {contract}")
    if "washbot_navigation.launch.py" in launch or "bt_navigator" in launch:
        failures.append("acceptance launch includes navigation")
    try:
        nav2_text = paths["nav2_config"].read_text(encoding="utf-8")
        debug_text = paths["debug_script"].read_text(encoding="utf-8")
    except OSError as error:
        failures.append(str(error))
        nav2_text = ""
        debug_text = ""
    if "autostart: false" not in nav2_text:
        failures.append("Nav2 autostart is not locked false")
    if "readonly FINAL_MOTION_CHAIN_READY=0" not in debug_text:
        failures.append("FINAL_MOTION_CHAIN_READY is not locked false")
    if "debug_protocol44_step44" not in debug_text:
        failures.append("debug.sh mode 39 is not wired")

    try:
        scenarios = load_tool("protocol44_fake_probe").run_scenarios()
    except Exception as error:  # evidence must report tool failures
        failures.append(f"fake scenario execution failed: {error}")
        scenarios = {}
    selected_scenarios = {
        name: scenarios.get(
            name, {"result": "MISSING", "reason": "missing_scenario"}
        )
        for name in REQUIRED_FAKE_SCENARIOS
    }
    for name, value in selected_scenarios.items():
        if value.get("result") != "PASS":
            failures.append(f"fake scenario {name} is not PASS")

    source_hashes = {
        name: sha256_file(path) if path.is_file() else ""
        for name, path in paths.items()
    }
    report: Dict[str, object] = {
        "schema": LOCAL_SCHEMA,
        "result": "PASS" if not failures else "FAIL",
        "stage": "4.4-local-development",
        "software_baseline": software_baseline,
        "real_hardware": False,
        "real_motion": False,
        "real_soak": False,
        "protocol44_base_link_accepted": False,
        "p44_base_ready": False,
        "local_contracts": {
            "dual_acceptance_lock": "PASS" if not any(
                "independent acceptance lock" in item for item in failures
            ) else "FAIL",
            "unique_final_topic_contract": "PASS" if (
                base.get("cmd_topic") == "/cmd_vel_final"
                and gate.get("output_topic") == "/cmd_vel_final"
            ) else "FAIL",
            "controlled_input_isolated": "PASS" if (
                arbiter.get("teleop_topic")
                == "/protocol44/base_acceptance/teleop"
            ) else "FAIL",
            "fixed_low_speed_limits": "PASS" if (
                gate.get("max_linear_x") == 0.10
                and gate.get("max_angular_z") == 0.20
            ) else "FAIL",
            "bounded_read_only_recorder": "PASS" if (
                "protocol44_base_acceptance_recorder" in launch
            ) else "FAIL",
            "navigation_excluded": "PASS" if (
                "washbot_navigation.launch.py" not in launch
            ) else "FAIL",
        },
        "fake_scenarios": selected_scenarios,
        "source_sha256": source_hashes,
        "deployment_locks": {
            "final_motion_chain_ready": False,
            "nav2_autostart": False,
            "base_driver_final_subscription_authorized": False,
            "motion_gate_output_enabled": False,
        },
        "real_acceptance": {
            "step41": "NOT_TESTED",
            "step42": "NOT_TESTED",
            "step43": "NOT_TESTED",
            "step44_base_link": "NOT_TESTED",
        },
        "limitations": [
            "the base-only acceptance launch was not started",
            (
                "no real command, UDP endpoint, robot, or multi-hour soak "
                "was used"
            ),
            (
                "local PASS cannot create protocol44_latest.json or "
                "P4.4-BASE READY"
            ),
        ],
        "failures": failures,
    }
    report["content_sha256"] = content_hash(report)
    return report


def resolve_path(review_path: pathlib.Path, raw_path: object) -> pathlib.Path:
    """Resolve review-relative evidence without relying on cwd."""
    value = pathlib.Path(str(raw_path)).expanduser()
    return value if value.is_absolute() else review_path.parent / value


def validate_hashed_entry(
    review_path: pathlib.Path,
    entry: object,
    label: str,
    failures: List[str],
) -> Optional[pathlib.Path]:
    """Validate one path/SHA-256 evidence reference."""
    if not isinstance(entry, dict):
        failures.append(f"{label} must be an object")
        return None
    path = resolve_path(review_path, entry.get("path", ""))
    if not path.is_file():
        failures.append(f"{label} file does not exist")
        return None
    expected = str(entry.get("sha256", ""))
    actual = sha256_file(path)
    if expected != actual:
        failures.append(f"{label} sha256 mismatch")
    return path


def validate_prerequisites(
    review_path: pathlib.Path, value: object, failures: List[str]
) -> None:
    """Bind the final review to real PASS reports from steps 4.1-4.3."""
    if not isinstance(value, dict):
        failures.append("prerequisites must be an object")
        return
    for name, schema in PREREQUISITE_SCHEMAS.items():
        path = validate_hashed_entry(
            review_path, value.get(name), f"prerequisites.{name}", failures
        )
        if path is None:
            continue
        try:
            report = load_object(path)
        except (OSError, ValueError, json.JSONDecodeError) as error:
            failures.append(str(error))
            continue
        if report.get("schema") != schema:
            failures.append(f"prerequisites.{name} schema mismatch")
        if report.get("result") != "PASS":
            failures.append(f"prerequisites.{name} is not PASS")
        if report.get("real_hardware") is not True:
            failures.append(f"prerequisites.{name} is not real hardware")
        if report.get("content_sha256") != content_hash(report):
            failures.append(f"prerequisites.{name} content hash mismatch")
        if report.get("failures") != []:
            failures.append(f"prerequisites.{name} contains failures")
        if name == "step42" and report.get("real_motion") is not True:
            failures.append("prerequisites.step42 lacks real motion")
        if name == "step43" and report.get("real_power_cycle") is not True:
            failures.append("prerequisites.step43 lacks real power cycle")


def validate_records(
    review_path: pathlib.Path,
    records: object,
    review: Dict[str, object],
    failures: List[str],
) -> None:
    """Validate bounded read-only records from each acceptance phase."""
    if not isinstance(records, list) or len(records) < 3:
        failures.append("at least three base acceptance records are required")
        return
    phases = set()
    total_duration = 0.0
    for index, entry in enumerate(records):
        path = validate_hashed_entry(
            review_path, entry, f"records[{index}]", failures
        )
        if path is None:
            continue
        try:
            record = load_object(path)
        except (OSError, ValueError, json.JSONDecodeError) as error:
            failures.append(str(error))
            continue
        if record.get("schema") != RECORD_SCHEMA:
            failures.append(f"records[{index}] schema mismatch")
        if record.get("result") != RESULT_REQUIRES_REVIEW:
            failures.append(f"records[{index}] result mismatch")
        if record.get("content_sha256") != content_hash(record):
            failures.append(f"records[{index}] content hash mismatch")
        for field, expected in (
            ("protocol44_base_link_accepted", False),
            ("read_only_recorder", True),
            ("publishes_velocity", False),
            ("calls_services", False),
        ):
            if record.get(field) is not expected:
                failures.append(f"records[{index}].{field} mismatch")
        metadata = record.get("metadata")
        if not isinstance(metadata, dict):
            failures.append(f"records[{index}].metadata missing")
            continue
        record_prerequisites = record.get("prerequisite_acceptance")
        review_prerequisites = review.get("prerequisites")
        if (
            not isinstance(record_prerequisites, dict)
            or not isinstance(review_prerequisites, dict)
        ):
            failures.append(
                f"records[{index}] prerequisite binding is missing"
            )
        else:
            for name in ("step41", "step42", "step43"):
                record_entry = record_prerequisites.get(name)
                review_entry = review_prerequisites.get(name)
                if (
                    not isinstance(record_entry, dict)
                    or not isinstance(review_entry, dict)
                    or record_entry.get("sha256")
                    != review_entry.get("sha256")
                ):
                    failures.append(
                        f"records[{index}] {name} prerequisite hash mismatch"
                    )
        for field in ("campaign_id", "hardware_id", "lower_firmware_id"):
            if metadata.get(field) != review.get(field):
                failures.append(f"records[{index}] {field} mismatch")
        if metadata.get("real_hardware") is not True:
            failures.append(f"records[{index}] is not real hardware")
        if metadata.get("real_motion") is not True:
            failures.append(f"records[{index}] is not real motion")
        if metadata.get("supervised") is not True:
            failures.append(f"records[{index}] is not supervised")
        phases.add(metadata.get("acceptance_phase"))
        duration = metadata.get("duration_s")
        if not isinstance(duration, (int, float)) or duration <= 0:
            failures.append(f"records[{index}] duration is invalid")
        else:
            total_duration += float(duration)
        if record.get("dropped_transition_records") != 0:
            failures.append(f"records[{index}] dropped transition evidence")
        command_metrics = record.get("command_metrics")
        if not isinstance(command_metrics, dict):
            failures.append(f"records[{index}] command metrics missing")
        else:
            for name in (
                "controlled_input",
                "selected",
                "collision_safe",
                "final",
            ):
                metrics = command_metrics.get(name)
                if (
                    not isinstance(metrics, dict)
                    or metrics.get("samples", 0) <= 0
                ):
                    failures.append(f"records[{index}] {name} has no samples")
    required_phases = {"wheels_raised", "low_speed_dry", "low_speed_wet"}
    if not required_phases.issubset(phases):
        failures.append("records do not cover all acceptance phases")
    soak = review.get("soak")
    if (
        isinstance(soak, dict)
        and total_duration < soak.get("duration_s", 0)
    ):
        failures.append(
            "record duration is shorter than declared soak duration"
        )


def validate_test_cases(value: object, failures: List[str]) -> None:
    """Require one evidence-bound PASS for each P4.4-BASE condition group."""
    if not isinstance(value, list):
        failures.append("test_cases must be an array")
        return
    cases = {}
    for index, item in enumerate(value):
        if not isinstance(item, dict):
            failures.append(f"test_cases[{index}] must be an object")
            continue
        name = item.get("case_id")
        if name not in REQUIRED_TEST_CASES:
            failures.append(f"test_cases[{index}].case_id is invalid")
        elif name in cases:
            failures.append(f"test case {name} is duplicated")
        else:
            cases[name] = item
    missing = sorted(set(REQUIRED_TEST_CASES) - set(cases))
    if missing:
        failures.append("required test cases missing: " + ", ".join(missing))
    for name, item in cases.items():
        if item.get("result") != "PASS":
            failures.append(f"test case {name} is not PASS")
        refs = item.get("evidence_refs")
        if not isinstance(refs, list) or not refs or not all(
            isinstance(ref, str) and ref for ref in refs
        ):
            failures.append(f"test case {name} has no evidence refs")


def validate_review(review_path: pathlib.Path) -> Dict[str, object]:
    """Validate a signed real campaign and produce final machine evidence."""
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
        ("real_motion", True),
        ("supervised", True),
        ("protocol44_base_link_accepted", True),
        ("p44_base_ready", True),
        ("final_motion_chain_ready", False),
        ("nav2_autostart", False),
    ):
        if review.get(field) is not expected:
            failures.append(f"review {field} must be {str(expected).lower()}")
    for field in (
        "campaign_id",
        "reviewed_at",
        "software_baseline",
        "lower_firmware_id",
        "configuration_sha256",
        "parameter_version",
        "hardware_id",
    ):
        value = review.get(field)
        if value in (None, "", "NOT_RECORDED", 0):
            failures.append(f"review {field} must be recorded")

    validate_prerequisites(review_path, review.get("prerequisites"), failures)
    validate_records(review_path, review.get("records"), review, failures)
    validate_test_cases(review.get("test_cases"), failures)

    graph = review.get("topic_graph")
    if not isinstance(graph, dict):
        failures.append("topic_graph must be an object")
        graph = {}
    expected_graph = {
        "base_driver_velocity_subscriptions": ["/cmd_vel_final"],
        "cmd_vel_final_publishers": ["/motion_gate"],
        "controlled_input_topics": ["/protocol44/base_acceptance/teleop"],
        "bypass_velocity_publishers": [],
        "navigation_nodes": [],
    }
    for name, expected in expected_graph.items():
        if graph.get(name) != expected:
            failures.append(f"topic_graph.{name} mismatch")

    soak = review.get("soak")
    if not isinstance(soak, dict):
        failures.append("soak must be an object")
        soak = {}
    duration = soak.get("duration_s")
    if not isinstance(duration, (int, float)) or duration < 7200:
        failures.append("soak.duration_s must be at least 7200")
    for name in (
        "protocol_error_delta",
        "unexplained_stop_count",
        "old_command_resume_count",
        "unexpected_nonzero_after_inhibit",
        "bypass_command_count",
        "dropped_evidence_records",
    ):
        if soak.get(name) != 0:
            failures.append(f"soak.{name} must be zero")
    if soak.get("log_rotation_passed") is not True:
        failures.append("soak.log_rotation_passed must be true")
    memory_growth = soak.get("memory_growth_mb")
    approved_growth = soak.get("approved_memory_growth_mb")
    if (
        not isinstance(memory_growth, (int, float))
        or not isinstance(approved_growth, (int, float))
        or memory_growth < 0
        or approved_growth < 0
        or memory_growth > approved_growth
    ):
        failures.append("soak memory growth exceeds the approved bound")

    artifacts = review.get("artifacts")
    if not isinstance(artifacts, list):
        failures.append("artifacts must be an array")
        artifacts = []
    kinds = set()
    for index, entry in enumerate(artifacts):
        if not isinstance(entry, dict):
            failures.append(f"artifacts[{index}] must be an object")
            continue
        kind = entry.get("kind")
        if kind not in REQUIRED_ARTIFACT_KINDS:
            failures.append(f"artifacts[{index}].kind is invalid")
        elif kind in kinds:
            failures.append(f"artifact {kind} is duplicated")
        else:
            kinds.add(kind)
        validate_hashed_entry(
            review_path, entry, f"artifacts[{index}]", failures
        )
    missing_artifacts = sorted(set(REQUIRED_ARTIFACT_KINDS) - kinds)
    if missing_artifacts:
        failures.append(
            "required artifacts missing: " + ", ".join(missing_artifacts)
        )

    signoff = review.get("signoff")
    if not isinstance(signoff, dict):
        failures.append("signoff must be an object")
        signoff = {}
    for role in REQUIRED_SIGNOFF_ROLES:
        value = signoff.get(role)
        if not isinstance(value, dict):
            failures.append(f"signoff.{role} must be an object")
        elif value.get("status") != "SIGNED" or not str(
            value.get("reviewed_by", "")
        ).strip():
            failures.append(f"signoff.{role} is incomplete")

    report: Dict[str, object] = {
        "schema": "washbot.protocol44.base-acceptance.v1",
        "result": "PASS" if not failures else "FAIL",
        "stage": "4.4-real-base-acceptance",
        "protocol44_base_link_accepted": not failures,
        "p44_base_ready": not failures,
        "p44_system_ready": False,
        "final_motion_chain_ready": False,
        "nav2_autostart": False,
        "software_baseline": review.get("software_baseline", ""),
        "lower_firmware_id": review.get("lower_firmware_id", ""),
        "configuration_sha256": review.get("configuration_sha256", ""),
        "parameter_version": review.get("parameter_version", 0),
        "hardware_id": review.get("hardware_id", ""),
        "review": {
            "path": str(review_path),
            "sha256": sha256_file(review_path),
        },
        "required_test_cases": list(REQUIRED_TEST_CASES),
        "required_artifact_kinds": list(REQUIRED_ARTIFACT_KINDS),
        "limitations": [
            "P4.4-SYSTEM READY is outside this acceptance",
            "TF, localization, and Nav2 remain unimplemented and locked",
        ],
        "failures": failures,
    }
    report["content_sha256"] = content_hash(report)
    return report


def write_report(
    report: Dict[str, object], output: Optional[pathlib.Path]
) -> None:
    """Print and optionally persist one evidence report."""
    rendered = json.dumps(report, indent=2, sort_keys=True) + "\n"
    print(rendered, end="")
    if output is not None:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(rendered, encoding="utf-8")


def build_parser() -> argparse.ArgumentParser:
    """Create the local/review-only command line."""
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--local-self-test", action="store_true")
    mode.add_argument("--review", type=pathlib.Path)
    parser.add_argument(
        "--workspace",
        type=pathlib.Path,
        default=pathlib.Path(__file__).resolve().parents[3],
    )
    parser.add_argument("--software-baseline", default="local-worktree")
    parser.add_argument("--output", type=pathlib.Path)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run local static/fake validation or real signed-review validation."""
    args = build_parser().parse_args(argv)
    report = (
        build_local_report(
            args.workspace.expanduser().resolve(), args.software_baseline
        )
        if args.local_self_test
        else validate_review(args.review.expanduser().resolve())
    )
    output = args.output.expanduser().resolve() if args.output else None
    write_report(report, output)
    if report["result"] == "PASS":
        return 0
    for failure in report.get("failures", []):
        print(f"[REJECTED] {failure}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
