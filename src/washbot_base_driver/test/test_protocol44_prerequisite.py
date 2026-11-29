#!/usr/bin/env python3
"""Unit tests for the Protocol 4.4 signed stage-0 gate."""

import hashlib
import importlib.util
import json
import pathlib


PACKAGE_ROOT = pathlib.Path(__file__).parents[1]
REPOSITORY_ROOT = pathlib.Path(__file__).parents[3]
MODULE_PATH = PACKAGE_ROOT / "tools" / "protocol44_prerequisite_check.py"
ADDENDUM_SOURCE = REPOSITORY_ROOT / "docs" / "protocol4_4_wire_addendum.md"
GOLDEN_SOURCE = (
    PACKAGE_ROOT / "test" / "data" / "protocol44_golden_frames.yaml"
)
SPEC = importlib.util.spec_from_file_location("protocol44_prerequisite", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


LOWER_IDENTITY = "lower-firmware-identity"


def sha256(path: pathlib.Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stage02_acceptance() -> dict:
    return {
        "schema": "washbot.protocol44.prerequisite-stage02-acceptance.v1",
        "result": "PASS",
        "real_hardware": True,
        "supervised_safety_validation": True,
        "performed_by_role": "lower_controller_engineer",
        "confirmed_by": "release-authority",
        "reviewed_at": "2026-08-14T11:51:10+08:00",
        "release_approved": True,
        "upper_git_sha": "a" * 40,
        "lower_firmware_unique_identity": LOWER_IDENTITY,
        "evidence_provenance": {
            "type": "signed_external_completion_attestation",
            "attestation_source": "user_instruction",
            "raw_records_custody": "project_offline_archive",
        },
        "test_cases": {name: "PASS" for name in MODULE.REQUIRED_CASES},
    }


def stage03_acceptance(addendum_path, golden_path) -> dict:
    return {
        "schema": "washbot.protocol44.prerequisite-stage03-acceptance.v1",
        "result": "PASS",
        "reviewed_at": "2026-08-14T12:11:22+08:00",
        "release_approved": True,
        "attestation_source": "user_instruction",
        "upper_git_sha": "a" * 40,
        "lower_firmware_unique_identity": LOWER_IDENTITY,
        "wire_contract": {
            "version": "0x01",
            "get_param_type": "0x13",
            "hard_timeout_ms": 500,
            "payload_lengths": {
                "SET_PARAM": 10,
                "PARAM_REPORT": 16,
                "CLEAR_FAULT": 6,
                "GET_PARAM": 4,
                "ACK": 10,
                "NACK": 10,
            },
        },
        "artifacts": {
            "wire_addendum": {
                "path": "docs/protocol4_4_wire_addendum.md",
                "sha256": sha256(addendum_path),
            },
            "golden_frames": {
                "path": (
                    "src/washbot_base_driver/test/data/"
                    "protocol44_golden_frames.yaml"
                ),
                "sha256": sha256(golden_path),
            },
        },
        "signatures": [
            {
                "role": "upper_computer_responsible",
                "status": "SIGNED",
            },
            {
                "role": "lower_controller_engineer",
                "status": "SIGNED",
            },
        ],
    }


def prerequisite(stage02_path, stage03_path) -> dict:
    return {
        "schema": "washbot.protocol44.prerequisite_acceptance.v1",
        "stage0_release": "GO",
        "stage_status": {
            "0.1": "PASS",
            "0.2": "PASS",
            "0.3": "PASS",
        },
        "stage02_acceptance": {"sha256": sha256(stage02_path)},
        "stage03_acceptance": {"sha256": sha256(stage03_path)},
        "capability_summary": {"PASS": 25, "FAIL": 0, "NOT_TESTED": 0},
        "capabilities": [{"status": "PASS"} for _ in range(25)],
        "lower_firmware": {"unique_identity": LOWER_IDENTITY},
        "safety_lock": {
            "final_motion_chain_ready": False,
            "motion_gate_output_enabled": False,
            "base_driver_subscribes_cmd_vel_final": False,
            "nav2_autostart": False,
            "offline_protocol44_development_allowed": True,
            "protocol44_real_motion_allowed": False,
        },
    }


def write_json(path: pathlib.Path, value: dict) -> None:
    path.write_text(
        json.dumps(value, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


def make_fixture(tmp_path, monkeypatch):
    stage02_path = tmp_path / "stage02.json"
    stage03_path = tmp_path / "stage03.json"
    prerequisite_path = tmp_path / "prerequisite.json"
    addendum_path = tmp_path / "wire_addendum.md"
    golden_path = tmp_path / "golden.yaml"
    addendum_path.write_text(
        ADDENDUM_SOURCE.read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    golden_path.write_text(
        GOLDEN_SOURCE.read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    write_json(stage02_path, stage02_acceptance())
    write_json(
        stage03_path,
        stage03_acceptance(addendum_path, golden_path),
    )
    write_json(
        prerequisite_path,
        prerequisite(stage02_path, stage03_path),
    )
    monkeypatch.setattr(MODULE, "git_is_current_or_ancestor", lambda *_: True)
    return {
        "stage02": stage02_path,
        "stage03": stage03_path,
        "prerequisite": prerequisite_path,
        "addendum": addendum_path,
        "golden": golden_path,
    }


def validate(paths):
    return MODULE.validate_release(
        paths["stage02"],
        paths["stage03"],
        paths["prerequisite"],
        paths["stage02"].parent,
        paths["addendum"],
        paths["golden"],
    )


def update_prerequisite_binding(paths):
    value = json.loads(paths["prerequisite"].read_text(encoding="utf-8"))
    value["stage02_acceptance"]["sha256"] = sha256(paths["stage02"])
    value["stage03_acceptance"]["sha256"] = sha256(paths["stage03"])
    write_json(paths["prerequisite"], value)


def test_signed_stage0_release_passes(tmp_path, monkeypatch):
    paths = make_fixture(tmp_path, monkeypatch)

    report = validate(paths)

    assert report["result"] == "PASS"
    assert report["stage0_release"] == "GO"
    assert report["real_motion_allowed"] is False
    assert report["failures"] == []


def test_missing_stage02_case_is_rejected(tmp_path, monkeypatch):
    paths = make_fixture(tmp_path, monkeypatch)
    value = json.loads(paths["stage02"].read_text(encoding="utf-8"))
    value["test_cases"]["physical_estop_trigger_clear"] = "NOT_TESTED"
    write_json(paths["stage02"], value)
    update_prerequisite_binding(paths)

    report = validate(paths)

    assert report["result"] == "FAIL"
    assert any("physical_estop" in item for item in report["failures"])


def test_mismatched_lower_firmware_is_rejected(tmp_path, monkeypatch):
    paths = make_fixture(tmp_path, monkeypatch)
    value = json.loads(paths["stage03"].read_text(encoding="utf-8"))
    value["lower_firmware_unique_identity"] = "different-firmware"
    write_json(paths["stage03"], value)
    update_prerequisite_binding(paths)

    report = validate(paths)

    assert report["result"] == "FAIL"
    assert any("固件唯一标识" in item for item in report["failures"])


def test_both_stage03_signatures_are_required(tmp_path, monkeypatch):
    paths = make_fixture(tmp_path, monkeypatch)
    value = json.loads(paths["stage03"].read_text(encoding="utf-8"))
    value["signatures"].pop()
    write_json(paths["stage03"], value)
    update_prerequisite_binding(paths)

    report = validate(paths)

    assert report["result"] == "FAIL"
    assert any("双方签署" in item for item in report["failures"])


def test_wire_version_0x44_is_rejected(tmp_path, monkeypatch):
    paths = make_fixture(tmp_path, monkeypatch)
    value = json.loads(paths["stage03"].read_text(encoding="utf-8"))
    value["wire_contract"]["version"] = "0x44"
    write_json(paths["stage03"], value)
    update_prerequisite_binding(paths)

    report = validate(paths)

    assert report["result"] == "FAIL"
    assert any("wire version" in item for item in report["failures"])


def test_tampered_addendum_is_rejected(tmp_path, monkeypatch):
    paths = make_fixture(tmp_path, monkeypatch)
    paths["addendum"].write_text("tampered\n", encoding="utf-8")

    report = validate(paths)

    assert report["result"] == "FAIL"
    assert any("wire_addendum SHA-256" in item for item in report["failures"])


def test_corrupt_golden_crc_is_rejected_even_when_rebound(
    tmp_path,
    monkeypatch,
):
    paths = make_fixture(tmp_path, monkeypatch)
    golden = json.loads(paths["golden"].read_text(encoding="utf-8"))
    golden["vectors"][0]["frame_hex"] = golden["vectors"][0][
        "frame_hex"
    ].replace("DE 2D", "DF 2D")
    write_json(paths["golden"], golden)
    stage03 = json.loads(paths["stage03"].read_text(encoding="utf-8"))
    stage03["artifacts"]["golden_frames"]["sha256"] = sha256(
        paths["golden"]
    )
    write_json(paths["stage03"], stage03)
    update_prerequisite_binding(paths)

    report = validate(paths)

    assert report["result"] == "FAIL"
    assert any("CRC不一致" in item for item in report["failures"])


def test_stage0_cannot_remain_no_go(tmp_path, monkeypatch):
    paths = make_fixture(tmp_path, monkeypatch)
    value = json.loads(paths["prerequisite"].read_text(encoding="utf-8"))
    value["stage0_release"] = "NO_GO"
    write_json(paths["prerequisite"], value)

    report = validate(paths)

    assert report["result"] == "FAIL"
    assert any("stage0_release" in item for item in report["failures"])


def test_motion_lock_cannot_be_opened_by_stage0(tmp_path, monkeypatch):
    paths = make_fixture(tmp_path, monkeypatch)
    value = json.loads(paths["prerequisite"].read_text(encoding="utf-8"))
    value["safety_lock"]["motion_gate_output_enabled"] = True
    write_json(paths["prerequisite"], value)

    report = validate(paths)

    assert report["result"] == "FAIL"
    assert any("运动链锁" in item for item in report["failures"])


def test_real_motion_cannot_be_allowed_by_stage0(tmp_path, monkeypatch):
    paths = make_fixture(tmp_path, monkeypatch)
    value = json.loads(paths["prerequisite"].read_text(encoding="utf-8"))
    value["safety_lock"]["protocol44_real_motion_allowed"] = True
    write_json(paths["prerequisite"], value)

    report = validate(paths)

    assert report["result"] == "FAIL"
    assert any("不得直接允许" in item for item in report["failures"])
