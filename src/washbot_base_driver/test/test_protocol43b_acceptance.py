#!/usr/bin/env python3
"""Unit tests for the Protocol 4.3-B reviewed-acceptance gate."""

import importlib.util
import json
import pathlib


MODULE_PATH = (
    pathlib.Path(__file__).parents[1]
    / "tools"
    / "protocol43b_acceptance_check.py"
)
SPEC = importlib.util.spec_from_file_location("protocol43b_acceptance", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


def evidence() -> dict:
    raw_sample = {
        key: [1000] * 4 if key == "distance_mm" else 0
        for key in MODULE.REQUIRED_RAW_ULTRASONIC_FIELDS
    }
    diagnostic_values = {
        key: "0" for key in MODULE.REQUIRED_DIAGNOSTIC_FIELDS
    }
    return {
        "schema": "washbot.protocol43b.supervised.v1",
        "result": "SUPERVISED_RECORD_REQUIRES_REVIEW",
        "motion_pass_is_never_inferred_automatically": True,
        "cmd_topic": "/cmd_vel_real_test",
        "limits": {"linear_m_s": 0.05, "angular_rad_s": 0.1},
        "formal_direction_masks": {
            "forward": "0x03",
            "reverse": "0x0C",
            "rotation": "0x0F",
            "mixed": "0x0F",
        },
        "field_contract": {
            "raw_ultrasonic_fields": list(
                MODULE.REQUIRED_RAW_ULTRASONIC_FIELDS
            ),
            "host_lock_diagnostic_fields": list(
                MODULE.REQUIRED_HOST_LOCK_DIAGNOSTIC_FIELDS
            ),
            "diagnostic_fields": list(MODULE.REQUIRED_DIAGNOSTIC_FIELDS),
        },
        "summary": {
            "command_changes": 0,
            "base_samples": 1,
            "ultrasonic_samples": 1,
            "diagnostic_changes": 1,
            "stop_events": 1,
        },
        "commands": [],
        "base_state": [{}],
        "ultrasonic_state": [raw_sample],
        "diagnostic_changes": [{"values": diagnostic_values}],
        "stop_events": [{}],
    }


def acceptance(evidence_hash: str) -> dict:
    return {
        "schema": "washbot.protocol43b.acceptance.v1",
        "result": "PASS",
        "real_hardware": True,
        "supervised_motion": True,
        "reviewed_by": "field-reviewer",
        "reviewed_at": "2026-07-31T18:00:00+08:00",
        "software_git_sha": "a" * 40,
        "evidence_file": "evidence.json",
        "evidence_sha256": evidence_hash,
        "test_cases": {name: "PASS" for name in MODULE.REQUIRED_CASES},
    }


def test_template_state_cannot_pass(tmp_path, monkeypatch):
    evidence_path = tmp_path / "evidence.json"
    evidence_path.write_text(json.dumps(evidence()), encoding="utf-8")
    acceptance_path = tmp_path / "acceptance.json"
    value = acceptance(MODULE.sha256_file(evidence_path))
    value["result"] = "NOT_TESTED"
    value["real_hardware"] = False
    acceptance_path.write_text(json.dumps(value), encoding="utf-8")
    monkeypatch.setattr(MODULE, "git_is_current_or_ancestor", lambda *_: True)

    report = MODULE.validate_acceptance(acceptance_path, tmp_path)

    assert report["result"] == "FAIL"
    assert any("result" in item for item in report["failures"])
    assert any("real_hardware" in item for item in report["failures"])


def test_reviewed_evidence_passes(tmp_path, monkeypatch):
    evidence_path = tmp_path / "evidence.json"
    evidence_path.write_text(json.dumps(evidence()), encoding="utf-8")
    acceptance_path = tmp_path / "acceptance.json"
    acceptance_path.write_text(
        json.dumps(acceptance(MODULE.sha256_file(evidence_path))),
        encoding="utf-8",
    )
    monkeypatch.setattr(MODULE, "git_is_current_or_ancestor", lambda *_: True)

    report = MODULE.validate_acceptance(acceptance_path, tmp_path)

    assert report["result"] == "PASS"
    assert report["failures"] == []


def test_modified_evidence_is_rejected(tmp_path, monkeypatch):
    evidence_path = tmp_path / "evidence.json"
    evidence_path.write_text(json.dumps(evidence()), encoding="utf-8")
    acceptance_path = tmp_path / "acceptance.json"
    value = acceptance(MODULE.sha256_file(evidence_path))
    acceptance_path.write_text(json.dumps(value), encoding="utf-8")
    evidence_path.write_text("{}", encoding="utf-8")
    monkeypatch.setattr(MODULE, "git_is_current_or_ancestor", lambda *_: True)

    report = MODULE.validate_acceptance(acceptance_path, tmp_path)

    assert report["result"] == "FAIL"
    assert any("sha256" in item for item in report["failures"])


def test_incomplete_recorder_field_contract_is_rejected(tmp_path, monkeypatch):
    evidence_value = evidence()
    evidence_value["field_contract"]["diagnostic_fields"].remove(
        "invalid_payloads"
    )
    evidence_path = tmp_path / "evidence.json"
    evidence_path.write_text(json.dumps(evidence_value), encoding="utf-8")
    acceptance_path = tmp_path / "acceptance.json"
    acceptance_path.write_text(
        json.dumps(acceptance(MODULE.sha256_file(evidence_path))),
        encoding="utf-8",
    )
    monkeypatch.setattr(MODULE, "git_is_current_or_ancestor", lambda *_: True)

    report = MODULE.validate_acceptance(acceptance_path, tmp_path)

    assert report["result"] == "FAIL"
    assert any("diagnostics" in item for item in report["failures"])


def test_missing_recorded_diagnostic_field_is_rejected(tmp_path, monkeypatch):
    evidence_value = evidence()
    evidence_value["diagnostic_changes"][0]["values"].pop("invalid_payloads")
    evidence_path = tmp_path / "evidence.json"
    evidence_path.write_text(json.dumps(evidence_value), encoding="utf-8")
    acceptance_path = tmp_path / "acceptance.json"
    acceptance_path.write_text(
        json.dumps(acceptance(MODULE.sha256_file(evidence_path))),
        encoding="utf-8",
    )
    monkeypatch.setattr(MODULE, "git_is_current_or_ancestor", lambda *_: True)

    report = MODULE.validate_acceptance(acceptance_path, tmp_path)

    assert report["result"] == "FAIL"
    assert any("invalid_payloads" in item for item in report["failures"])
