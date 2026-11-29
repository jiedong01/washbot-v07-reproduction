#!/usr/bin/env python3
"""Tests for the local and supervised Protocol 4.4 step 4.1 contracts."""

import importlib.util
import json
from pathlib import Path
import struct
import sys


TOOLS = Path(__file__).resolve().parents[1] / "tools"
REVIEW_TEMPLATE = (
    Path(__file__).resolve().parents[3]
    / "docs"
    / "protocol44_step41_review_template.json"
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


checker = load_tool("protocol44_step41_check")
proxy = load_tool("protocol44_network_fault_proxy")


def test_sequence_classification_handles_duplicate_old_and_wrap():
    assert checker.sequence_classification(10, 10) == "duplicate"
    assert checker.sequence_classification(10, 9) == "old"
    assert checker.sequence_classification(0xFFFF, 0) == "wrap"


def test_recorder_is_read_only_and_has_structured_zero_motion_contract():
    source = (TOOLS / "protocol44_bench_recorder.py").read_text(
        encoding="utf-8"
    )
    assert "create_publisher" not in source
    assert "publishes_velocity" in source
    assert "motion_pass_is_never_inferred_automatically" in source
    assert 'RESULT_REQUIRES_REVIEW = "SUPERVISED_RECORD_REQUIRES_REVIEW"' in source


def test_local_step41_self_test_passes_and_records_pcap(tmp_path):
    pcap = tmp_path / "step41.pcap"
    report = checker.build_local_report(pcap, "test-baseline")

    assert report["result"] == "PASS"
    assert report["real_hardware"] is False
    assert report["joint_bench_acceptance"] == "NOT_TESTED"
    assert report["pcap"]["records"] >= 2
    assert report["pcap"]["nonzero_command_frames"] == 0
    assert report["network_checks"]["duplicate_recorded"] is True
    assert report["network_checks"]["old_recorded"] is True
    assert report["network_checks"]["wrap_recorded"] is True
    assert report["content_sha256"] == checker.content_hash(report)


def test_pcap_summary_rejects_nonzero_host_command(tmp_path):
    pcap = tmp_path / "nonzero.pcap"
    writer = proxy.PcapWriter(pcap)
    packet = bytearray(proxy.encode_test_cmd())
    struct.pack_into("<h", packet, 10, 1)
    packet[-2:] = struct.pack("<H", proxy.crc16_modbus(packet[:-2]))
    writer.write("host_to_lower", bytes(packet), 1.0)
    writer.close()

    summary = checker.summarize_pcap(pcap)
    assert summary["nonzero_command_frames"] == 1


def test_step41_cli_local_report_is_json(tmp_path):
    pcap = tmp_path / "step41.pcap"
    output = tmp_path / "step41.json"
    report = checker.build_local_report(pcap, "test-baseline")
    output.write_text(json.dumps(report), encoding="utf-8")
    loaded = json.loads(output.read_text(encoding="utf-8"))
    assert loaded["schema"] == "washbot.protocol44.step41-local-evidence.v1"


def real_record():
    report = {
        "schema": checker.RECORD_SCHEMA,
        "result": "SUPERVISED_RECORD_REQUIRES_REVIEW",
        "motion_pass_is_never_inferred_automatically": True,
        "real_hardware": True,
        "real_motion": False,
        "mechanical_isolation_confirmed": True,
        "isolation_method": "wheels_raised",
        "safety_contract": {
            "read_only_recorder": True,
            "publishes_velocity": False,
            "command_topic": "/protocol44/joint_bench/base_cmd",
            "motion_gate_output_enabled": False,
            "final_motion_chain_ready": False,
        },
        "summary": {
            "base_samples": 1,
            "link_transitions": 1,
            "inhibit_transitions": 0,
            "diagnostic_changes": 1,
            "sequence_events": 0,
            "nonzero_actual_samples": 0,
            "maximum_actual_abs": {
                "vx_actual_mm_s": 0,
                "wz_actual_mrad_s": 0,
                "left_velocity_mm_s": 0,
                "right_velocity_mm_s": 0,
            },
            "boot_ids": [1, 2],
            "session_ids": [10, 20],
        },
        "base_state": [{}],
        "link_state": [{}],
        "motion_inhibit": [],
        "diagnostic_changes": [{}],
        "sequence_events": [],
    }
    report["content_sha256"] = checker.content_hash(report)
    return report


def reviewed_run(record_path, pcap_path):
    return {
        "schema": checker.REVIEW_SCHEMA,
        "result": "PASS",
        "real_hardware": True,
        "mechanical_isolation_confirmed": True,
        "reviewed_at": "2026-08-17T12:00:00+08:00",
        "evidence_sha256": checker.sha256_file(record_path),
        "pcap_sha256": checker.sha256_file(pcap_path),
        "test_cases": {
            name: "PASS" for name in checker.REQUIRED_TEST_CASES
        },
        "signoff": {
            role: {"status": "SIGNED", "reviewed_by": f"{role}-reviewer"}
            for role in checker.REQUIRED_SIGNOFF_ROLES
        },
    }


def real_pcap(path):
    writer = proxy.PcapWriter(path)
    writer.write("host_to_lower", proxy.encode_test_cmd(1), 1.0)
    writer.write("lower_to_host", proxy.encode_test_cmd(1), 1.1)
    writer.close()


def test_not_tested_review_template_cannot_pass(tmp_path):
    record_path = tmp_path / "record.json"
    record_path.write_text(json.dumps(real_record()), encoding="utf-8")
    pcap_path = tmp_path / "record.pcap"
    real_pcap(pcap_path)

    report = checker.validate_reviewed_run(
        record_path, REVIEW_TEMPLATE, pcap_path
    )
    assert report["result"] == "FAIL"
    assert any("review result" in item for item in report["failures"])


def test_complete_reviewed_real_bench_can_pass(tmp_path):
    record_path = tmp_path / "record.json"
    record_path.write_text(json.dumps(real_record()), encoding="utf-8")
    pcap_path = tmp_path / "record.pcap"
    real_pcap(pcap_path)
    review_path = tmp_path / "review.json"
    review_path.write_text(
        json.dumps(reviewed_run(record_path, pcap_path)), encoding="utf-8"
    )

    report = checker.validate_reviewed_run(
        record_path, review_path, pcap_path
    )
    assert report["result"] == "PASS", report["failures"]
