#!/usr/bin/env python3
"""Tests for Protocol 4.4 step 4.2 calibration evidence contracts."""

import importlib.util
import json
from pathlib import Path
import sys


TOOLS = Path(__file__).resolve().parents[1] / "tools"
REVIEW_TEMPLATE = (
    Path(__file__).resolve().parents[3]
    / "docs"
    / "protocol44_step42_review_template.json"
)


def load_tool(name):
    path = TOOLS / f"{name}.py"
    specification = importlib.util.spec_from_file_location(
        f"test_{name}", path
    )
    module = importlib.util.module_from_spec(specification)
    assert specification.loader is not None
    sys.modules[specification.name] = module
    specification.loader.exec_module(module)
    return module


checker = load_tool("protocol44_step42_check")


def write_report(path, report):
    report["content_sha256"] = checker.content_hash(report)
    path.write_text(json.dumps(report), encoding="utf-8")


def brake_record(surface, load_state, direction, mode):
    return {
        "schema": "washbot.protocol44.step42-brake-record.v1",
        "result": "SUPERVISED_RECORD_REQUIRES_REVIEW",
        "motion_pass_is_never_inferred_automatically": True,
        "read_only_recorder": True,
        "publishes_velocity": False,
        "metadata": {
            "scenario_id": f"{surface}-{load_state}-{direction}-{mode}",
            "surface": surface,
            "load_state": load_state,
            "direction": direction,
            "requested_mode": mode,
            "target_speed": 0.2,
            "real_hardware": True,
            "real_motion": True,
            "supervised": True,
            "hardware_id": "base-001",
            "lower_firmware_id": "fw-001",
            "operator": "operator-001",
        },
        "summary": {
            "base_samples": 10,
            "link_transitions": 1,
            "brake_events": 1,
        },
        "brake_events": [{"mode": mode}],
        "base_state": [{}],
        "link_state": [{}],
    }


def ultrasonic_record(direction, condition):
    return {
        "schema": "washbot.protocol44.step42-ultrasonic-record.v1",
        "result": "SUPERVISED_RECORD_REQUIRES_REVIEW",
        "motion_pass_is_never_inferred_automatically": True,
        "read_only_recorder": True,
        "publishes_velocity": False,
        "metadata": {
            "scenario_id": f"{direction}-{condition}",
            "direction": direction,
            "surface": "dry" if condition == "dry_reference" else "wet",
            "material": condition,
            "obstacle_id": "soft-target-001",
            "target_speed": 0.1,
            "real_hardware": True,
            "real_motion": True,
            "supervised": True,
            "hardware_id": "base-001",
            "lower_firmware_id": "fw-001",
            "operator": "operator-001",
        },
        "summary": {
            "ultrasonic_samples": 10,
            "base_samples": 10,
            "link_transitions": 1,
            "state_events": 2,
        },
        "state_events": [{"stop_mask": 1}],
        "ultrasonic_state": [{"distance_mm": [100] * 4}],
        "base_state": [{}],
        "link_state": [{}],
    }


def complete_review(tmp_path):
    brake_evidence = []
    for surface in ("dry", "wet"):
        for load_state in ("unloaded", "loaded"):
            for direction in (
                "forward",
                "reverse",
                "rotate_left",
                "rotate_right",
            ):
                for mode in ("STOP", "QUICK_STOP"):
                    stem = f"brake-{surface}-{load_state}-{direction}-{mode}"
                    path = tmp_path / f"{stem}.json"
                    write_report(
                        path,
                        brake_record(surface, load_state, direction, mode),
                    )
                    brake_evidence.append(
                        {"path": path.name, "sha256": checker.sha256_file(path)}
                    )

    ultrasonic_evidence = []
    directions = ("forward", "reverse", "rotate_left", "rotate_right")
    for direction, condition in zip(
        directions, checker.REQUIRED_ENVIRONMENT_CONDITIONS
    ):
        path = tmp_path / f"ultrasonic-{direction}-{condition}.json"
        write_report(path, ultrasonic_record(direction, condition))
        ultrasonic_evidence.append(
            {"path": path.name, "sha256": checker.sha256_file(path)}
        )

    parameters = {
        "a_brake_m_s2": 0.8,
        "t_delay_s": 0.1,
        "d_margin_m": 0.05,
        "d_buffer_m": 0.03,
        "hard_stop_distance_m": 0.25,
        "release_hysteresis_m": 0.05,
        "rotation_factor": 1.0,
    }
    conditions = (
        ("dry", "unloaded", "forward"),
        ("dry", "loaded", "reverse"),
        ("wet", "unloaded", "rotate_left"),
        ("wet", "loaded", "rotate_right"),
        ("wet", "loaded", "forward"),
        ("wet", "unloaded", "reverse"),
        ("dry", "loaded", "rotate_left"),
        ("dry", "unloaded", "rotate_right"),
    )
    trials = []
    for surface, load_state, direction in conditions:
        calculated = checker.stopping_distance(0.2, 0.8, 0.1, 0.05)
        warning = checker.warning_distance(0.2, 0.8, 0.1, 0.05, 0.03)
        trials.append(
            {
                "surface": surface,
                "load_state": load_state,
                "direction": direction,
                "speed_m_s": 0.2,
                "calculated_stop_distance_m": calculated,
                "calculated_warning_distance_m": warning,
                "observed_stop_distance_m": calculated,
                "approved_limit_m": calculated + 0.05,
                "result": "PASS",
            }
        )
    return {
        "schema": checker.REVIEW_SCHEMA,
        "result": "PASS",
        "real_hardware": True,
        "supervised_motion": True,
        "reviewed_at": "2026-08-17T16:00:00+08:00",
        "software_baseline": "test-baseline",
        "hardware_id": "base-001",
        "lower_firmware_id": "fw-001",
        "prerequisites": {
            "step41_real": "PASS",
            "low_speed_direction": "PASS",
            "physical_estop": "PASS",
        },
        "test_cases": {
            name: "PASS" for name in checker.REQUIRED_TEST_CASES
        },
        "brake_matrix": {
            name: "PASS" for name in checker.REQUIRED_BRAKE_MATRIX
        },
        "ultrasonic_cases": {
            name: "PASS" for name in checker.REQUIRED_ULTRASONIC_CASES
        },
        "parameters": parameters,
        "stopping_distance_trials": trials,
        "blind_zone_measurements": [
            {
                "sensor_id": sensor_id,
                "blind_zone_m": 0.05,
                "enclosure_clearance_m": 0.02,
                "minimum_safe_hard_stop_distance_m": 0.2,
                "result": "PASS",
            }
            for sensor_id in checker.REQUIRED_SENSOR_IDS
        ],
        "environment_measurements": [
            {
                "condition": condition,
                "sample_count": 100,
                "median_error_m": 0.01,
                "max_abs_error_m": 0.03,
                "invalid_rate": 0.01,
                "result": "PASS",
            }
            for condition in checker.REQUIRED_ENVIRONMENT_CONDITIONS
        ],
        "evidence": {
            "brake": brake_evidence,
            "ultrasonic": ultrasonic_evidence,
        },
        "signoff": {
            role: {"status": "SIGNED", "reviewed_by": f"{role}-reviewer"}
            for role in checker.REQUIRED_SIGNOFF_ROLES
        },
    }


def test_recorders_are_read_only_and_require_supervised_review():
    for name in (
        "protocol44_brake_recorder.py",
        "protocol44_ultrasonic_recorder.py",
    ):
        source = (TOOLS / name).read_text(encoding="utf-8")
        assert "create_publisher" not in source
        assert 'RESULT_REQUIRES_REVIEW = "SUPERVISED_RECORD_REQUIRES_REVIEW"' in source
        assert '"publishes_velocity": False' in source


def test_synthetic_stop_and_quick_stop_are_distinct():
    report = checker.build_local_report("test-baseline")
    stop = report["synthetic_braking"]["STOP"]
    quick = report["synthetic_braking"]["QUICK_STOP"]

    assert quick["duration_s"] < stop["duration_s"]
    assert quick["distance_m"] < stop["distance_m"]
    assert quick["peak_decel_m_s2"] > stop["peak_decel_m_s2"]


def test_stopping_distance_is_monotonic():
    distances = [
        checker.stopping_distance(speed, 0.8, 0.1, 0.05)
        for speed in (0.0, 0.1, 0.2, 0.4)
    ]
    warnings = [
        checker.warning_distance(speed, 0.8, 0.1, 0.05, 0.03)
        for speed in (0.0, 0.1, 0.2, 0.4)
    ]
    assert distances == sorted(distances)
    assert warnings == sorted(warnings)
    assert all(
        abs(warning - distance - 0.03) <= 1.0e-12
        for warning, distance in zip(warnings, distances)
    )


def test_local_report_passes_without_claiming_real_calibration():
    report = checker.build_local_report("test-baseline")

    assert report["result"] == "PASS"
    assert report["real_hardware"] is False
    assert report["real_motion"] is False
    assert report["real_calibration_acceptance"] == "NOT_TESTED"
    assert report["calibration_parameters"] == "NOT_MEASURED"
    assert report["deployment_locks"]["final_motion_chain_ready"] is False
    assert report["content_sha256"] == checker.content_hash(report)


def test_not_tested_template_cannot_pass():
    report = checker.validate_review(REVIEW_TEMPLATE)

    assert report["result"] == "FAIL"
    assert any("review result" in failure for failure in report["failures"])


def test_complete_supervised_review_can_pass(tmp_path):
    review_path = tmp_path / "review.json"
    review_path.write_text(
        json.dumps(complete_review(tmp_path)), encoding="utf-8"
    )

    report = checker.validate_review(review_path)

    assert report["result"] == "PASS", report["failures"]


def test_tampered_evidence_is_rejected(tmp_path):
    review = complete_review(tmp_path)
    review_path = tmp_path / "review.json"
    review_path.write_text(json.dumps(review), encoding="utf-8")
    evidence_path = tmp_path / review["evidence"]["brake"][0]["path"]
    evidence_path.write_text("{}", encoding="utf-8")

    report = checker.validate_review(review_path)

    assert report["result"] == "FAIL"
    assert any("sha256 mismatch" in failure for failure in report["failures"])
