#!/usr/bin/env python3
"""Tests for Protocol 4.4 step 4.3 maintenance evidence contracts."""

import importlib.util
import json
from pathlib import Path
import sys


TOOLS = Path(__file__).resolve().parents[1] / "tools"
REVIEW_TEMPLATE = (
    Path(__file__).resolve().parents[3]
    / "docs"
    / "protocol44_step43_review_template.json"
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


checker = load_tool("protocol44_step43_check")


def operation(case_id):
    return {
        "case_id": case_id,
        "result": "PASS",
        "request_type": "GET_PARAM",
        "response": "ACK",
        "transaction_id": 1,
        "result_code": 0,
        "error_code": 0,
        "value_before": 150,
        "value_after": 150,
        "value_after_reboot": 150,
        "parameter_version_before": 1,
        "parameter_version_after": 1,
        "parameter_version_after_reboot": 1,
        "source_after_reboot": "NOT_APPLICABLE",
        "persisted_after_reboot": False,
        "committed_write_count_before": 0,
        "committed_write_count_after": 0,
        "fault_bit_after": False,
    }


def complete_operations():
    values = {name: operation(name) for name in checker.REQUIRED_CASES}
    values["volatile_write_readback"].update(
        request_type="SET_PARAM",
        value_after=160,
        parameter_version_after=2,
    )
    values["volatile_reboot_restore"].update(
        request_type="FLASH_BOOT",
        response="BOOT",
        transaction_id=0,
        value_after=160,
        parameter_version_after=2,
        source_after_reboot="FLASH",
        persisted_after_reboot=True,
    )
    values["persistent_write_reboot"].update(
        request_type="SET_PARAM",
        value_after=170,
        value_after_reboot=170,
        parameter_version_after=2,
        parameter_version_after_reboot=2,
        source_after_reboot="FLASH",
        persisted_after_reboot=True,
        committed_write_count_after=1,
    )
    nack_cases = {
        "invalid_parameter_nack": 0x0003,
        "out_of_range_nack": 0x0005,
        "moving_write_nack": 0x0007,
        "duplicate_conflict_nack": 0x000D,
    }
    for name, error_code in nack_cases.items():
        values[name].update(
            request_type="SET_PARAM",
            response="NACK",
            result_code=1,
            error_code=error_code,
        )
    for name in (
        "ack_loss_identical_retry",
        "duplicate_transaction_single_write",
    ):
        values[name].update(
            request_type="SET_PARAM",
            value_before=170,
            value_after=171,
            value_after_reboot=171,
            parameter_version_before=2,
            parameter_version_after=3,
            parameter_version_after_reboot=3,
            source_after_reboot="FLASH",
            persisted_after_reboot=True,
            committed_write_count_before=1,
            committed_write_count_after=2,
        )
    values["power_loss_no_torn_commit"].update(
        request_type="SET_PARAM",
        response="TIMEOUT",
        value_before=170,
        value_after=170,
        value_after_reboot=170,
        parameter_version_before=2,
        parameter_version_after=2,
        parameter_version_after_reboot=2,
        source_after_reboot="FLASH",
        persisted_after_reboot=True,
        committed_write_count_before=1,
        committed_write_count_after=1,
    )
    values["flash_write_failure_no_change"].update(
        request_type="SET_PARAM",
        response="NACK",
        result_code=3,
        error_code=0x000B,
    )
    values["primary_crc_fallback"].update(
        request_type="FLASH_BOOT",
        response="BOOT",
        transaction_id=0,
        value_before=180,
        value_after=180,
        value_after_reboot=175,
        expected_fallback_value=175,
        parameter_version_before=3,
        parameter_version_after=3,
        parameter_version_after_reboot=2,
        source_after_reboot="FLASH",
        persisted_after_reboot=True,
        committed_write_count_before=2,
        committed_write_count_after=2,
    )
    values["all_banks_invalid_default_fallback"].update(
        request_type="FLASH_BOOT",
        response="BOOT",
        transaction_id=0,
        value_before=175,
        value_after=175,
        value_after_reboot=150,
        expected_default_value=150,
        parameter_version_before=2,
        parameter_version_after=2,
        parameter_version_after_reboot=1,
        source_after_reboot="DEFAULT",
    )
    for name in (
        "clear_active_recoverable_nack",
        "clear_estop_nack",
        "clear_obstacle_nack",
    ):
        values[name].update(
            request_type="CLEAR_FAULT",
            response="NACK",
            result_code=1,
            error_code=0x0008,
            fault_bit_after=True,
        )
    values["clear_recovered_fault_ack"].update(
        request_type="CLEAR_FAULT",
        fault_bit_after=False,
    )
    values["known_good_restore"].update(
        request_type="SET_PARAM",
        value_before=180,
        value_after=150,
        value_after_reboot=150,
        expected_known_good_value=150,
        parameter_version_before=3,
        parameter_version_after=4,
        parameter_version_after_reboot=4,
        source_after_reboot="FLASH",
        persisted_after_reboot=True,
        committed_write_count_before=2,
        committed_write_count_after=3,
    )
    return list(values.values())


def write_record(path):
    record = {
        "schema": checker.RECORD_SCHEMA,
        "result": "SUPERVISED_RECORD_REQUIRES_REVIEW",
        "maintenance_pass_is_never_inferred_automatically": True,
        "read_only_recorder": True,
        "publishes_velocity": False,
        "invokes_maintenance_services": False,
        "controls_power": False,
        "metadata": {
            "campaign_id": "campaign-001",
            "real_hardware": True,
            "real_motion": False,
            "supervised": True,
            "isolation_method": "wheels_raised",
            "hardware_id": "base-001",
            "lower_firmware_id": "lower-001",
            "software_baseline": "software-001",
            "operator": "operator-001",
        },
        "summary": {
            "maintenance_transitions": 20,
            "base_samples": 100,
            "link_transitions": 5,
            "diagnostic_changes": 5,
            "boot_ids": [10, 11, 12],
            "parameter_versions": [1, 2, 3, 4],
            "completed_transactions_max": 10,
            "failed_transactions_max": 5,
            "retries_max": 2,
            "nonzero_actual_velocity_samples": 0,
        },
        "maintenance_status": [{}],
        "base_state": [{}],
        "link_state": [{}],
        "diagnostic_changes": [{}],
    }
    record["content_sha256"] = checker.content_hash(record)
    path.write_text(json.dumps(record), encoding="utf-8")


def complete_review(tmp_path):
    record_path = tmp_path / "maintenance-record.json"
    write_record(record_path)
    artifacts = []
    for kind in checker.REQUIRED_ARTIFACT_KINDS:
        path = tmp_path / f"{kind}.evidence"
        path.write_text(f"signed {kind}\n", encoding="utf-8")
        artifacts.append(
            {"kind": kind, "path": path.name, "sha256": checker.sha256_file(path)}
        )
    parameters = {
        param_id: index + 1
        for index, param_id in enumerate(checker.REQUIRED_PARAM_IDS)
    }
    return {
        "schema": checker.REVIEW_SCHEMA,
        "result": "PASS",
        "real_hardware": True,
        "real_motion": False,
        "supervised": True,
        "real_power_cycle": True,
        "software_controls_power": False,
        "campaign_id": "campaign-001",
        "reviewed_at": "2026-08-17T18:00:00+08:00",
        "software_baseline": "software-001",
        "hardware_id": "base-001",
        "lower_firmware_id": "lower-001",
        "prerequisites": {
            "step41_real": "PASS",
            "step42_real": "PASS",
            "physical_estop": "PASS",
            "known_good_snapshot_approved": "PASS",
        },
        "parameter_snapshots": {
            "before": {
                "parameter_version": 1,
                "source": "FLASH",
                "parameters": dict(parameters),
            },
            "known_good": {
                "parameter_version": 1,
                "source": "FLASH",
                "parameters": dict(parameters),
            },
            "final": {
                "parameter_version": 4,
                "source": "FLASH",
                "parameters": dict(parameters),
            },
        },
        "operations": complete_operations(),
        "flash": {
            "structure_version": 1,
            "crc_checked": True,
            "commit_marker_checked": True,
            "dual_bank_confirmed": True,
            "power_removed_by_hardware_operator": True,
            "known_good_restored": True,
            "committed_write_count_before": 100,
            "committed_write_count_after": 103,
            "approved_write_budget": 6,
        },
        "evidence": {
            "maintenance_records": [
                {
                    "path": record_path.name,
                    "sha256": checker.sha256_file(record_path),
                }
            ],
            "artifacts": artifacts,
        },
        "signoff": {
            role: {"status": "SIGNED", "reviewed_by": f"{role}-reviewer"}
            for role in checker.REQUIRED_SIGNOFF_ROLES
        },
    }


def test_fake_flash_and_maintenance_local_contract_passes():
    report = checker.build_local_report("test-baseline")

    assert report["result"] == "PASS"
    assert len(report["fake_scenarios"]) == 14
    assert report["writes_to_physical_flash"] == 0
    assert report["real_maintenance_acceptance"] == "NOT_TESTED"
    assert report["deployment_locks"]["software_power_control_enabled"] is False
    assert report["content_sha256"] == checker.content_hash(report)


def test_maintenance_recorder_is_read_only():
    source = (TOOLS / "protocol44_maintenance_recorder.py").read_text(
        encoding="utf-8"
    )

    assert "create_publisher" not in source
    assert "create_client" not in source
    assert "subprocess" not in source
    assert '"invokes_maintenance_services": False' in source
    assert '"controls_power": False' in source


def test_not_tested_template_cannot_pass():
    report = checker.validate_review(REVIEW_TEMPLATE)

    assert report["result"] == "FAIL"
    assert any("review result" in failure for failure in report["failures"])


def test_complete_signed_review_can_pass(tmp_path):
    review_path = tmp_path / "review.json"
    review_path.write_text(
        json.dumps(complete_review(tmp_path)), encoding="utf-8"
    )

    report = checker.validate_review(review_path)

    assert report["result"] == "PASS", report["failures"]


def test_tampered_recorder_evidence_is_rejected(tmp_path):
    review = complete_review(tmp_path)
    review_path = tmp_path / "review.json"
    review_path.write_text(json.dumps(review), encoding="utf-8")
    record_path = tmp_path / review["evidence"]["maintenance_records"][0]["path"]
    record_path.write_text("{}", encoding="utf-8")

    report = checker.validate_review(review_path)

    assert report["result"] == "FAIL"
    assert any("sha256 mismatch" in failure for failure in report["failures"])


def test_torn_write_claim_is_rejected(tmp_path):
    review = complete_review(tmp_path)
    for case in review["operations"]:
        if case["case_id"] == "power_loss_no_torn_commit":
            case["value_after_reboot"] += 1
    review_path = tmp_path / "review.json"
    review_path.write_text(json.dumps(review), encoding="utf-8")

    report = checker.validate_review(review_path)

    assert report["result"] == "FAIL"
    assert any("torn or partial" in failure for failure in report["failures"])


def test_unclearable_fault_claim_is_rejected(tmp_path):
    review = complete_review(tmp_path)
    for case in review["operations"]:
        if case["case_id"] == "clear_estop_nack":
            case["fault_bit_after"] = False
    review_path = tmp_path / "review.json"
    review_path.write_text(json.dumps(review), encoding="utf-8")

    report = checker.validate_review(review_path)

    assert report["result"] == "FAIL"
    assert any("clear_estop_nack" in failure for failure in report["failures"])
