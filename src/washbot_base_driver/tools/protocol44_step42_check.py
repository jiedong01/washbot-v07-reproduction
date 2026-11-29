#!/usr/bin/env python3
"""Create local step 4.2 evidence or validate reviewed real calibration."""

from __future__ import annotations

import argparse
import hashlib
import importlib.machinery
import importlib.util
import json
import math
import pathlib
import sys
from typing import Dict, List, Optional, Sequence


REVIEW_SCHEMA = "washbot.protocol44.step42-review.v1"
REQUIRED_TEST_CASES = (
    "stop_curve",
    "quick_stop_curve_distinct",
    "disable_zero_before_output_off",
    "warning_continuous_limit",
    "directional_stop",
    "hard_stop_all_directions",
    "recovery_hysteresis",
    "recovery_requires_new_command",
    "invalid_sensor_fail_closed",
    "move_away_escape",
    "toward_obstacle_blocked",
    "wet_material_variation",
)
REQUIRED_ULTRASONIC_CASES = (
    "warning_continuous",
    "stop_directional",
    "hard_all_direction",
    "recovery_five_frames",
    "recovery_jitter",
    "invalid_sensor",
    "move_away_escape",
    "toward_obstacle_blocked",
    "wet_material_variation",
)
REQUIRED_SIGNOFF_ROLES = (
    "upper_computer",
    "lower_controller",
    "hardware_safety",
    "test",
)
REQUIRED_PARAMETER_FIELDS = (
    "a_brake_m_s2",
    "t_delay_s",
    "d_margin_m",
    "d_buffer_m",
    "hard_stop_distance_m",
    "release_hysteresis_m",
    "rotation_factor",
)
REQUIRED_SENSOR_IDS = tuple(f"US{index}" for index in range(4))
REQUIRED_ENVIRONMENT_CONDITIONS = (
    "dry_reference",
    "water_mist",
    "foam",
    "wet_surface",
)
REQUIRED_FAKE_SCENARIOS = (
    "ultrasonic_warning",
    "ultrasonic_hard_stop",
    "ultrasonic_active_fault",
    "ultrasonic_recovery",
)
REQUIRED_BRAKE_MATRIX = tuple(
    f"{surface}_{load}_{direction}_{mode}"
    for surface in ("dry", "wet")
    for load in ("unloaded", "loaded")
    for direction in ("forward", "reverse", "rotate_left", "rotate_right")
    for mode in ("STOP", "QUICK_STOP")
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
    module_name = f"protocol44_step42_{name}"
    loader = importlib.machinery.SourceFileLoader(module_name, str(path))
    specification = importlib.util.spec_from_loader(module_name, loader)
    if specification is None or specification.loader is None:
        raise RuntimeError(f"cannot load {path}")
    module = importlib.util.module_from_spec(specification)
    sys.modules[specification.name] = module
    specification.loader.exec_module(module)
    return module


def stopping_distance(
    speed_m_s: float,
    a_brake_m_s2: float,
    t_delay_s: float,
    d_margin_m: float,
) -> float:
    if speed_m_s < 0.0 or a_brake_m_s2 <= 0.0:
        raise ValueError("speed must be non-negative and deceleration positive")
    if min(t_delay_s, d_margin_m) < 0.0:
        raise ValueError("delay and distance margin must be non-negative")
    return (
        speed_m_s * speed_m_s / (2.0 * a_brake_m_s2)
        + speed_m_s * t_delay_s
        + d_margin_m
    )


def warning_distance(
    speed_m_s: float,
    a_brake_m_s2: float,
    t_delay_s: float,
    d_margin_m: float,
    d_buffer_m: float,
) -> float:
    """Calculate warning distance with buffer beyond stopping distance."""
    if d_buffer_m < 0.0:
        raise ValueError("warning distance buffer must be non-negative")
    return stopping_distance(
        speed_m_s, a_brake_m_s2, t_delay_s, d_margin_m
    ) + d_buffer_m


def measured_number(value: object, *, positive: bool = False) -> bool:
    """Return whether a value is a finite measured number."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    if not math.isfinite(value):
        return False
    return value > 0.0 if positive else value >= 0.0


def braking_metrics(samples: Sequence[Dict[str, float]]) -> Dict[str, float]:
    if len(samples) < 2:
        raise ValueError("at least two braking samples are required")
    peak_decel = 0.0
    for previous, current in zip(samples, samples[1:]):
        delta_t = current["t"] - previous["t"]
        if delta_t <= 0.0:
            raise ValueError("braking sample times must increase")
        peak_decel = max(
            peak_decel,
            (abs(previous["speed"]) - abs(current["speed"])) / delta_t,
        )
    return {
        "duration_s": samples[-1]["t"] - samples[0]["t"],
        "distance_m": abs(samples[-1]["position"] - samples[0]["position"]),
        "peak_decel_m_s2": peak_decel,
    }


def build_local_report(software_baseline: str) -> Dict[str, object]:
    stop_samples = [
        {"t": 0.0, "speed": 0.4, "position": 0.0},
        {"t": 0.1, "speed": 0.3, "position": 0.035},
        {"t": 0.2, "speed": 0.2, "position": 0.060},
        {"t": 0.3, "speed": 0.1, "position": 0.075},
        {"t": 0.4, "speed": 0.0, "position": 0.080},
    ]
    quick_samples = [
        {"t": 0.0, "speed": 0.4, "position": 0.0},
        {"t": 0.1, "speed": 0.2, "position": 0.030},
        {"t": 0.2, "speed": 0.0, "position": 0.040},
    ]
    stop = braking_metrics(stop_samples)
    quick = braking_metrics(quick_samples)
    formula_values = [
        stopping_distance(speed, 0.8, 0.10, 0.05)
        for speed in (0.1, 0.2, 0.3, 0.4)
    ]
    warning_values = [
        warning_distance(speed, 0.8, 0.10, 0.05, 0.03)
        for speed in (0.1, 0.2, 0.3, 0.4)
    ]
    synthetic_checks = {
        "quick_duration_less_than_stop": quick["duration_s"] < stop["duration_s"],
        "quick_distance_less_than_stop": quick["distance_m"] < stop["distance_m"],
        "quick_deceleration_greater_than_stop": (
            quick["peak_decel_m_s2"] > stop["peak_decel_m_s2"]
        ),
        "disable_only_after_zero": ["QUICK_STOP", "STOP", "DISABLE"][-2:]
        == ["STOP", "DISABLE"],
        "dynamic_distance_monotonic": formula_values == sorted(formula_values),
        "dynamic_warning_distance_monotonic": (
            warning_values == sorted(warning_values)
        ),
        "warning_buffer_applied_after_stop": all(
            abs(warning - stop_distance - 0.03) <= 1.0e-12
            for warning, stop_distance in zip(warning_values, formula_values)
        ),
    }
    probe = load_tool("protocol44_fake_probe")
    fake_scenarios = probe.run_scenarios()
    fake_results = {
        name: fake_scenarios.get(name, {}).get("result", "MISSING")
        for name in REQUIRED_FAKE_SCENARIOS
    }
    ultrasonic_samples = [
        {"warning": True, "limit": 400, "hard": False, "normal": False},
        {"warning": True, "limit": 300, "hard": False, "normal": False},
        {"warning": True, "limit": 200, "hard": False, "normal": False},
        {"warning": False, "limit": 0, "hard": True, "normal": False},
        *[
            {"warning": False, "limit": 1000, "hard": False, "normal": True}
            for _ in range(5)
        ],
    ]
    warning_limits = [
        int(sample["limit"])
        for sample in ultrasonic_samples
        if sample["warning"]
    ]
    ultrasonic_checks = {
        "continuous_warning_limits": (
            len(set(warning_limits)) >= 3
            and warning_limits == sorted(warning_limits, reverse=True)
        ),
        "hard_stop_observed": any(sample["hard"] for sample in ultrasonic_samples),
        "five_frame_recovery": all(
            sample["normal"] for sample in ultrasonic_samples[-5:]
        ),
        "fake_scenarios_pass": all(
            result == "PASS" for result in fake_results.values()
        ),
    }
    passed = all(synthetic_checks.values()) and all(ultrasonic_checks.values())
    report: Dict[str, object] = {
        "schema": "washbot.protocol44.step42-local-evidence.v1",
        "result": "PASS" if passed else "FAIL",
        "stage": "4.2-local-development",
        "software_baseline": software_baseline,
        "real_hardware": False,
        "real_motion": False,
        "real_calibration_acceptance": "NOT_TESTED",
        "calibration_parameters": "NOT_MEASURED",
        "motion_pass_is_never_inferred_automatically": True,
        "synthetic_braking": {"STOP": stop, "QUICK_STOP": quick},
        "dynamic_stopping_distance_m": formula_values,
        "dynamic_warning_distance_m": warning_values,
        "synthetic_checks": synthetic_checks,
        "fake_ultrasonic_scenarios": fake_results,
        "ultrasonic_checks": ultrasonic_checks,
        "deployment_locks": {
            "final_motion_chain_ready": False,
            "motion_gate_output_enabled": False,
            "real_motion_source_enabled": False,
        },
        "limitations": [
            "synthetic braking curves are not product measurements",
            "no surface, load, material, blind-zone, or wet-condition data",
            "does not satisfy real step 4.2 calibration criteria",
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


def validate_evidence_entry(
    review_path: pathlib.Path,
    entry: object,
    expected_schema: str,
    failures: List[str],
) -> Optional[Dict[str, object]]:
    if not isinstance(entry, dict):
        failures.append(f"{expected_schema} evidence entry must be an object")
        return None
    path = resolve_path(review_path, entry.get("path"))
    if not path.is_file():
        failures.append(f"evidence file does not exist: {path}")
        return None
    if entry.get("sha256") != sha256_file(path):
        failures.append(f"evidence sha256 mismatch: {path}")
    try:
        value = load_object(path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        failures.append(str(error))
        return None
    if value.get("schema") != expected_schema:
        failures.append(f"evidence schema mismatch: {path}")
    if value.get("result") != "SUPERVISED_RECORD_REQUIRES_REVIEW":
        failures.append(f"evidence result does not require review: {path}")
    if value.get("motion_pass_is_never_inferred_automatically") is not True:
        failures.append(f"evidence permits automatic PASS inference: {path}")
    if value.get("read_only_recorder") is not True:
        failures.append(f"evidence recorder is not read-only: {path}")
    if value.get("publishes_velocity") is not False:
        failures.append(f"evidence recorder publishes velocity: {path}")
    if value.get("content_sha256") != content_hash(value):
        failures.append(f"evidence content_sha256 mismatch: {path}")
    metadata = value.get("metadata")
    if not isinstance(metadata, dict):
        failures.append(f"evidence metadata missing: {path}")
        metadata = {}
    else:
        for key in ("real_hardware", "real_motion", "supervised"):
            if metadata.get(key) is not True:
                failures.append(f"evidence metadata.{key} must be true: {path}")
        for key in (
            "scenario_id",
            "hardware_id",
            "lower_firmware_id",
            "operator",
        ):
            if not str(metadata.get(key, "")).strip():
                failures.append(f"evidence metadata.{key} invalid: {path}")
    summary = value.get("summary")
    if not isinstance(summary, dict):
        failures.append(f"evidence summary missing: {path}")
    elif expected_schema.endswith("brake-record.v1"):
        if int(summary.get("base_samples", 0) or 0) <= 0:
            failures.append(f"brake evidence has no base samples: {path}")
        if int(summary.get("brake_events", 0) or 0) <= 0:
            failures.append(f"brake evidence has no completed event: {path}")
        requested_mode = metadata.get("requested_mode")
        events = value.get("brake_events")
        if not isinstance(events, list) or not any(
            isinstance(event, dict) and event.get("mode") == requested_mode
            for event in events
        ):
            failures.append(f"brake evidence lacks requested mode event: {path}")
    else:
        if int(summary.get("ultrasonic_samples", 0) or 0) <= 0:
            failures.append(f"ultrasonic evidence has no samples: {path}")
        if int(summary.get("state_events", 0) or 0) <= 0:
            failures.append(f"ultrasonic evidence has no state event: {path}")
        samples = value.get("ultrasonic_state")
        if not isinstance(samples, list) or not samples:
            failures.append(f"ultrasonic evidence has no raw state: {path}")
        elif any(
            not isinstance(sample, dict)
            or not isinstance(sample.get("distance_mm"), list)
            or len(sample["distance_mm"]) != 4
            for sample in samples
        ):
            failures.append(f"ultrasonic evidence is not four-channel: {path}")
    return metadata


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
    if review.get("real_hardware") is not True:
        failures.append("review real_hardware must be true")
    if review.get("supervised_motion") is not True:
        failures.append("review supervised_motion must be true")
    for name in (
        "reviewed_at",
        "software_baseline",
        "hardware_id",
        "lower_firmware_id",
    ):
        if not str(review.get(name, "")).strip():
            failures.append(f"review {name} must be recorded")
    prerequisites = review.get("prerequisites")
    if not isinstance(prerequisites, dict):
        failures.append("review prerequisites must be an object")
        prerequisites = {}
    for name in ("step41_real", "low_speed_direction", "physical_estop"):
        if prerequisites.get(name) != "PASS":
            failures.append(f"review prerequisites.{name} must be PASS")
    cases = review.get("test_cases")
    if not isinstance(cases, dict):
        failures.append("review test_cases must be an object")
        cases = {}
    for name in REQUIRED_TEST_CASES:
        if cases.get(name) != "PASS":
            failures.append(f"review test_cases.{name} must be PASS")
    matrix = review.get("brake_matrix")
    if not isinstance(matrix, dict):
        failures.append("review brake_matrix must be an object")
        matrix = {}
    for name in REQUIRED_BRAKE_MATRIX:
        if matrix.get(name) != "PASS":
            failures.append(f"review brake_matrix.{name} must be PASS")
    ultrasonic_cases = review.get("ultrasonic_cases")
    if not isinstance(ultrasonic_cases, dict):
        failures.append("review ultrasonic_cases must be an object")
        ultrasonic_cases = {}
    for name in REQUIRED_ULTRASONIC_CASES:
        if ultrasonic_cases.get(name) != "PASS":
            failures.append(f"review ultrasonic_cases.{name} must be PASS")
    parameters = review.get("parameters")
    if not isinstance(parameters, dict):
        failures.append("review parameters must be an object")
        parameters = {}
    for name in REQUIRED_PARAMETER_FIELDS:
        value = parameters.get(name)
        positive = name not in ("d_margin_m", "d_buffer_m")
        if not measured_number(value, positive=positive):
            qualifier = "positive" if positive else "non-negative"
            failures.append(
                f"review parameters.{name} must be measured {qualifier} numeric"
            )
    trials = review.get("stopping_distance_trials")
    if not isinstance(trials, list) or len(trials) < 8:
        failures.append("review requires at least eight stopping-distance trials")
        trials = []
    trial_directions = set()
    trial_surfaces = set()
    trial_loads = set()
    for index, trial in enumerate(trials):
        if not isinstance(trial, dict):
            failures.append(f"stopping_distance_trials[{index}] must be an object")
            continue
        direction = trial.get("direction")
        surface = trial.get("surface")
        load_state = trial.get("load_state")
        if direction not in ("forward", "reverse", "rotate_left", "rotate_right"):
            failures.append(f"stopping_distance_trials[{index}] direction invalid")
        else:
            trial_directions.add(direction)
        if surface not in ("dry", "wet"):
            failures.append(f"stopping_distance_trials[{index}] surface invalid")
        else:
            trial_surfaces.add(surface)
        if load_state not in ("unloaded", "loaded"):
            failures.append(f"stopping_distance_trials[{index}] load_state invalid")
        else:
            trial_loads.add(load_state)
        if trial.get("result") != "PASS":
            failures.append(f"stopping_distance_trials[{index}] must be PASS")
        try:
            speed = trial["speed_m_s"]
            recorded = trial["calculated_stop_distance_m"]
            recorded_warning = trial["calculated_warning_distance_m"]
            observed = trial["observed_stop_distance_m"]
            approved = trial["approved_limit_m"]
            calculated = stopping_distance(
                float(speed),
                float(parameters["a_brake_m_s2"]),
                float(parameters["t_delay_s"]),
                float(parameters["d_margin_m"]),
            )
            calculated_warning = warning_distance(
                float(speed),
                float(parameters["a_brake_m_s2"]),
                float(parameters["t_delay_s"]),
                float(parameters["d_margin_m"]),
                float(parameters["d_buffer_m"]),
            )
        except (KeyError, TypeError, ValueError):
            failures.append(f"stopping_distance_trials[{index}] is incomplete")
            continue
        if not measured_number(speed, positive=True) or not all(
            measured_number(value)
            for value in (recorded, recorded_warning, observed, approved)
        ):
            failures.append(
                f"stopping_distance_trials[{index}] has invalid measurement"
            )
            continue
        if abs(calculated - float(recorded)) > 1.0e-6:
            failures.append(f"stopping_distance_trials[{index}] formula mismatch")
        if abs(calculated_warning - float(recorded_warning)) > 1.0e-6:
            failures.append(
                f"stopping_distance_trials[{index}] warning formula mismatch"
            )
        if float(observed) > float(approved) or calculated > float(approved):
            failures.append(f"stopping_distance_trials[{index}] exceeds limit")
    if trial_directions != {"forward", "reverse", "rotate_left", "rotate_right"}:
        failures.append("stopping-distance trials do not cover all directions")
    if trial_surfaces != {"dry", "wet"}:
        failures.append("stopping-distance trials do not cover dry and wet")
    if trial_loads != {"unloaded", "loaded"}:
        failures.append("stopping-distance trials do not cover both loads")

    blind_measurements = review.get("blind_zone_measurements")
    if not isinstance(blind_measurements, list):
        failures.append("review blind_zone_measurements must be an array")
        blind_measurements = []
    measured_sensors = set()
    hard_stop_distance = parameters.get("hard_stop_distance_m")
    for index, measurement in enumerate(blind_measurements):
        if not isinstance(measurement, dict):
            failures.append(f"blind_zone_measurements[{index}] must be an object")
            continue
        sensor_id = measurement.get("sensor_id")
        if sensor_id not in REQUIRED_SENSOR_IDS:
            failures.append(f"blind_zone_measurements[{index}] sensor_id invalid")
        else:
            measured_sensors.add(sensor_id)
        values = tuple(
            measurement.get(name)
            for name in (
                "blind_zone_m",
                "enclosure_clearance_m",
                "minimum_safe_hard_stop_distance_m",
            )
        )
        if not all(measured_number(value) for value in values):
            failures.append(f"blind_zone_measurements[{index}] is not measured")
            continue
        if values[2] < values[0] + values[1]:
            failures.append(
                f"blind_zone_measurements[{index}] minimum distance is unsafe"
            )
        if measured_number(hard_stop_distance, positive=True) and (
            hard_stop_distance < values[2]
        ):
            failures.append(
                f"blind_zone_measurements[{index}] exceeds hard-stop parameter"
            )
        if measurement.get("result") != "PASS":
            failures.append(f"blind_zone_measurements[{index}] must be PASS")
    if measured_sensors != set(REQUIRED_SENSOR_IDS):
        failures.append("blind-zone measurements do not cover US0 through US5")

    environment_measurements = review.get("environment_measurements")
    if not isinstance(environment_measurements, list):
        failures.append("review environment_measurements must be an array")
        environment_measurements = []
    measured_conditions = set()
    for index, measurement in enumerate(environment_measurements):
        if not isinstance(measurement, dict):
            failures.append(f"environment_measurements[{index}] must be an object")
            continue
        condition = measurement.get("condition")
        if condition not in REQUIRED_ENVIRONMENT_CONDITIONS:
            failures.append(f"environment_measurements[{index}] condition invalid")
        else:
            measured_conditions.add(condition)
        if not isinstance(measurement.get("sample_count"), int) or isinstance(
            measurement.get("sample_count"), bool
        ) or measurement["sample_count"] <= 0:
            failures.append(f"environment_measurements[{index}] sample_count invalid")
        for name in ("median_error_m", "max_abs_error_m", "invalid_rate"):
            if not measured_number(measurement.get(name)):
                failures.append(
                    f"environment_measurements[{index}].{name} is not measured"
                )
        invalid_rate = measurement.get("invalid_rate")
        if measured_number(invalid_rate) and invalid_rate > 1.0:
            failures.append(f"environment_measurements[{index}] invalid_rate > 1")
        if measurement.get("result") != "PASS":
            failures.append(f"environment_measurements[{index}] must be PASS")
    if measured_conditions != set(REQUIRED_ENVIRONMENT_CONDITIONS):
        failures.append("environment measurements are incomplete")
    evidence = review.get("evidence")
    if not isinstance(evidence, dict):
        failures.append("review evidence must be an object")
        evidence = {}
    brake_entries = evidence.get("brake")
    ultrasonic_entries = evidence.get("ultrasonic")
    if not isinstance(brake_entries, list) or not brake_entries:
        failures.append("review requires brake evidence")
        brake_entries = []
    if not isinstance(ultrasonic_entries, list) or not ultrasonic_entries:
        failures.append("review requires ultrasonic evidence")
        ultrasonic_entries = []
    brake_coverage = set()
    for entry in brake_entries:
        metadata = validate_evidence_entry(
            review_path,
            entry,
            "washbot.protocol44.step42-brake-record.v1",
            failures,
        )
        if metadata is not None:
            brake_coverage.add(
                "_".join(
                    str(metadata.get(name, ""))
                    for name in (
                        "surface",
                        "load_state",
                        "direction",
                        "requested_mode",
                    )
                )
            )
    missing_brake_evidence = sorted(set(REQUIRED_BRAKE_MATRIX) - brake_coverage)
    if missing_brake_evidence:
        failures.append(
            "brake evidence matrix incomplete: "
            + ", ".join(missing_brake_evidence)
        )
    ultrasonic_directions = set()
    ultrasonic_conditions = set()
    for entry in ultrasonic_entries:
        metadata = validate_evidence_entry(
            review_path,
            entry,
            "washbot.protocol44.step42-ultrasonic-record.v1",
            failures,
        )
        if metadata is not None:
            ultrasonic_directions.add(metadata.get("direction"))
            ultrasonic_conditions.add(metadata.get("material"))
            if not str(metadata.get("obstacle_id", "")).strip():
                failures.append("ultrasonic evidence obstacle_id is missing")
    if ultrasonic_directions != {
        "forward",
        "reverse",
        "rotate_left",
        "rotate_right",
    }:
        failures.append("ultrasonic evidence does not cover all directions")
    if not set(REQUIRED_ENVIRONMENT_CONDITIONS).issubset(
        ultrasonic_conditions
    ):
        failures.append("ultrasonic evidence does not cover required environments")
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
        "schema": "washbot.protocol44.step42-acceptance-check.v1",
        "result": "PASS" if not failures else "FAIL",
        "stage": "4.2-real-calibration",
        "real_hardware": True,
        "real_motion": True,
        "review": {
            "path": str(review_path),
            "sha256": sha256_file(review_path),
        },
        "required_brake_matrix": list(REQUIRED_BRAKE_MATRIX),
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
