#!/usr/bin/env python3
"""Validate the signed Protocol 4.4 stage-0 prerequisite release."""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import re
import subprocess
from typing import Any, Dict, List


REQUIRED_CASES = (
    "odometry_direction_scale_1m_360",
    "mcu_reboot_timestamp_ticks_reset",
    "upper_communication_interruption",
    "lower_communication_interruption",
    "ros_command_watchdog",
    "lower_valid_ms_lease",
    "communication_hard_timeout_500ms",
    "invalid_frames_do_not_refresh_watchdog",
    "driver_fault_trigger_clear",
    "encoder_fault_trigger_clear",
    "physical_estop_trigger_clear",
    "hardware_interlock",
    "estop_interlock_not_software_bypassable",
    "stop_brake_baseline",
    "quick_stop_brake_baseline",
    "no_old_velocity_restore",
    "single_channel_ultrasonic_fault_real_injection",
)

EXPECTED_VECTOR_TYPES = {
    "set_param_hard_stop_distance_150mm_persist": 0x10,
    "get_param_hard_stop_distance": 0x13,
    "param_report_hard_stop_distance_runtime_version_42": 0x11,
    "ack_set_param_version_42": 0x7E,
    "clear_fault_mask_2_confirmed": 0x12,
    "nack_clear_fault_condition_active_version_42": 0x7F,
}

EXPECTED_PAYLOAD_LENGTHS = {
    0x10: 10,
    0x11: 16,
    0x12: 6,
    0x13: 4,
    0x7E: 10,
    0x7F: 10,
}


def load_object(path: pathlib.Path) -> Dict[str, Any]:
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"{path}顶层必须是JSON object")
    return value


def sha256_file(path: pathlib.Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def parse_wire_integer(value: Any) -> int:
    if not isinstance(value, str):
        raise ValueError("线协议整数必须是0x前缀字符串")
    return int(value, 0)


def parse_hex_bytes(value: Any) -> bytes:
    if not isinstance(value, str):
        raise ValueError("字节串必须是十六进制字符串")
    return bytes.fromhex(value)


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


def validate_golden_frames(
    golden_path: pathlib.Path,
    failures: List[str],
) -> None:
    try:
        golden = load_object(golden_path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        failures.append(str(error))
        return

    if golden.get("schema") != "washbot.protocol44.golden-frames.v1":
        failures.append("golden frames schema无效")
    if golden.get("wire_version") != "0x01":
        failures.append("golden frames wire_version必须为0x01")
    if golden.get("byte_order") != "little":
        failures.append("golden frames byte_order必须为little")
    crc_contract = golden.get("crc")
    if not isinstance(crc_contract, dict):
        failures.append("golden frames crc必须是object")
        crc_contract = {}
    if crc_contract.get("check_value") != "0x4B37":
        failures.append("golden frames CRC标准检查值必须为0x4B37")
    if crc16_modbus(b"123456789") != 0x4B37:
        failures.append("检查器CRC16-MODBUS实现不符合标准检查值")

    vectors = golden.get("vectors")
    if not isinstance(vectors, list):
        failures.append("golden frames vectors必须是array")
        return
    seen_names = set()
    for index, vector in enumerate(vectors):
        prefix = f"golden vector[{index}]"
        if not isinstance(vector, dict):
            failures.append(f"{prefix}必须是object")
            continue
        name = vector.get("name")
        if not isinstance(name, str):
            failures.append(f"{prefix}.name无效")
            continue
        seen_names.add(name)
        try:
            message_type = parse_wire_integer(vector.get("type"))
            sequence = parse_wire_integer(vector.get("seq"))
            expected_crc = parse_wire_integer(vector.get("crc16"))
            payload = parse_hex_bytes(vector.get("payload_hex"))
            frame = parse_hex_bytes(vector.get("frame_hex"))
        except (TypeError, ValueError) as error:
            failures.append(f"{prefix}字段无法解析: {error}")
            continue

        if EXPECTED_VECTOR_TYPES.get(name) != message_type:
            failures.append(f"{prefix}名称与type不匹配")
        expected_length = EXPECTED_PAYLOAD_LENGTHS.get(message_type)
        if expected_length is None:
            failures.append(f"{prefix}type未纳入签署集合")
            continue
        if vector.get("payload_len") != expected_length:
            failures.append(f"{prefix}声明payload长度无效")
        if len(payload) != expected_length:
            failures.append(f"{prefix}实际payload长度无效")
        if len(frame) != 10 + expected_length:
            failures.append(f"{prefix}完整帧长度无效")
            continue
        if frame[:2] != b"\xAA\x55" or frame[2] != 0x01:
            failures.append(f"{prefix}帧头或wire version无效")
        if frame[3] != message_type:
            failures.append(f"{prefix}帧type与声明不一致")
        if int.from_bytes(frame[4:6], "little") != sequence:
            failures.append(f"{prefix}帧seq与声明不一致")
        if int.from_bytes(frame[6:8], "little") != expected_length:
            failures.append(f"{prefix}帧len与签署长度不一致")
        if frame[8:-2] != payload:
            failures.append(f"{prefix}帧payload与声明不一致")
        actual_crc = int.from_bytes(frame[-2:], "little")
        calculated_crc = crc16_modbus(frame[:-2])
        if actual_crc != expected_crc or calculated_crc != expected_crc:
            failures.append(f"{prefix}CRC不一致")

        if message_type in (0x10, 0x13):
            transaction_id = int.from_bytes(payload[:2], "little")
            if transaction_id == 0 or transaction_id != sequence:
                failures.append(f"{prefix}transaction_id必须等于非零seq")
        if message_type == 0x11 and payload[7] != 0:
            failures.append(f"{prefix}PARAM_REPORT reserved必须为0")
        if message_type == 0x12:
            confirm_code = int.from_bytes(payload[4:6], "little")
            if confirm_code != 0xA55A:
                failures.append(f"{prefix}CLEAR_FAULT confirm_code无效")
        if message_type == 0x7E:
            if payload[3] != 0 or payload[4:6] != b"\x00\x00":
                failures.append(f"{prefix}ACK结果码或错误码无效")
        if message_type == 0x7F:
            if payload[3] == 0 or payload[4:6] == b"\x00\x00":
                failures.append(f"{prefix}NACK结果码或错误码无效")

    if seen_names != set(EXPECTED_VECTOR_TYPES):
        failures.append("golden frames必须且只能包含六个签署向量")


def validate_stage02(
    acceptance: Dict[str, Any],
    prerequisite: Dict[str, Any],
    repository: pathlib.Path,
    failures: List[str],
) -> None:
    if acceptance.get("schema") != (
        "washbot.protocol44.prerequisite-stage02-acceptance.v1"
    ):
        failures.append("stage0.2 acceptance schema无效")
    if acceptance.get("result") != "PASS":
        failures.append("stage0.2 result必须为PASS")
    if acceptance.get("real_hardware") is not True:
        failures.append("real_hardware必须为true")
    if acceptance.get("supervised_safety_validation") is not True:
        failures.append("supervised_safety_validation必须为true")
    if acceptance.get("performed_by_role") != "lower_controller_engineer":
        failures.append("performed_by_role必须为lower_controller_engineer")
    if not str(acceptance.get("confirmed_by", "")).strip():
        failures.append("confirmed_by不能为空")
    if not str(acceptance.get("reviewed_at", "")).strip():
        failures.append("reviewed_at不能为空")
    if acceptance.get("release_approved") is not True:
        failures.append("stage0.2 release_approved必须为true")

    test_cases = acceptance.get("test_cases")
    if not isinstance(test_cases, dict):
        failures.append("test_cases必须是object")
        test_cases = {}
    for name in REQUIRED_CASES:
        if test_cases.get(name) != "PASS":
            failures.append(f"test_cases.{name}必须为PASS")

    provenance = acceptance.get("evidence_provenance")
    if not isinstance(provenance, dict):
        failures.append("evidence_provenance必须是object")
        provenance = {}
    if provenance.get("type") != "signed_external_completion_attestation":
        failures.append("evidence_provenance.type无效")
    if not str(provenance.get("attestation_source", "")).strip():
        failures.append("evidence_provenance.attestation_source不能为空")
    if not str(provenance.get("raw_records_custody", "")).strip():
        failures.append("evidence_provenance.raw_records_custody不能为空")

    upper_sha = str(acceptance.get("upper_git_sha", ""))
    if not git_is_current_or_ancestor(repository, upper_sha):
        failures.append("stage0.2 upper_git_sha不是当前HEAD或其祖先")

    lower_firmware = prerequisite.get("lower_firmware")
    if not isinstance(lower_firmware, dict):
        failures.append("prerequisite.lower_firmware必须是object")
        lower_firmware = {}
    expected_identity = str(lower_firmware.get("unique_identity", ""))
    if acceptance.get("lower_firmware_unique_identity") != expected_identity:
        failures.append("stage0.2下位机固件唯一标识与前置基线不一致")


def validate_stage03(
    acceptance: Dict[str, Any],
    prerequisite: Dict[str, Any],
    repository: pathlib.Path,
    addendum_path: pathlib.Path,
    golden_path: pathlib.Path,
    failures: List[str],
) -> None:
    expected_schema = (
        "washbot.protocol44.prerequisite-stage03-acceptance.v1"
    )
    if acceptance.get("schema") != expected_schema:
        failures.append("stage0.3 acceptance schema无效")
    if acceptance.get("result") != "PASS":
        failures.append("stage0.3 result必须为PASS")
    if acceptance.get("release_approved") is not True:
        failures.append("stage0.3 release_approved必须为true")
    if not str(acceptance.get("reviewed_at", "")).strip():
        failures.append("stage0.3 reviewed_at不能为空")
    if not str(acceptance.get("attestation_source", "")).strip():
        failures.append("stage0.3 attestation_source不能为空")

    upper_sha = str(acceptance.get("upper_git_sha", ""))
    if not git_is_current_or_ancestor(repository, upper_sha):
        failures.append("stage0.3 upper_git_sha不是当前HEAD或其祖先")

    lower_firmware = prerequisite.get("lower_firmware")
    if not isinstance(lower_firmware, dict):
        lower_firmware = {}
    expected_identity = str(lower_firmware.get("unique_identity", ""))
    if acceptance.get("lower_firmware_unique_identity") != expected_identity:
        failures.append("stage0.3下位机固件唯一标识与前置基线不一致")

    signatures = acceptance.get("signatures")
    if not isinstance(signatures, list):
        failures.append("stage0.3 signatures必须是array")
        signatures = []
    signed_roles = {
        item.get("role")
        for item in signatures
        if isinstance(item, dict) and item.get("status") == "SIGNED"
    }
    required_roles = {
        "upper_computer_responsible",
        "lower_controller_engineer",
    }
    if signed_roles != required_roles:
        failures.append("stage0.3必须由上下位机双方签署")

    wire_contract = acceptance.get("wire_contract")
    if not isinstance(wire_contract, dict):
        failures.append("stage0.3 wire_contract必须是object")
        wire_contract = {}
    if wire_contract.get("version") != "0x01":
        failures.append("stage0.3 wire version必须为0x01")
    if wire_contract.get("get_param_type") != "0x13":
        failures.append("stage0.3 GET_PARAM type必须为0x13")
    if wire_contract.get("hard_timeout_ms") != 500:
        failures.append("stage0.3硬超时必须为500ms")
    payload_lengths = wire_contract.get("payload_lengths")
    expected_lengths = {
        "SET_PARAM": 10,
        "PARAM_REPORT": 16,
        "CLEAR_FAULT": 6,
        "GET_PARAM": 4,
        "ACK": 10,
        "NACK": 10,
    }
    if payload_lengths != expected_lengths:
        failures.append("stage0.3维护消息payload长度表无效")

    artifacts = acceptance.get("artifacts")
    if not isinstance(artifacts, dict):
        failures.append("stage0.3 artifacts必须是object")
        artifacts = {}
    artifact_contract = (
        (
            "wire_addendum",
            "docs/protocol4_4_wire_addendum.md",
            addendum_path,
        ),
        (
            "golden_frames",
            "src/washbot_base_driver/test/data/"
            "protocol44_golden_frames.yaml",
            golden_path,
        ),
    )
    for name, expected_path, actual_path in artifact_contract:
        item = artifacts.get(name)
        if not isinstance(item, dict):
            failures.append(f"stage0.3 artifacts.{name}必须是object")
            continue
        if item.get("path") != expected_path:
            failures.append(f"stage0.3 artifacts.{name}.path无效")
        try:
            actual_sha = sha256_file(actual_path)
        except OSError as error:
            failures.append(str(error))
            continue
        if item.get("sha256") != actual_sha:
            failures.append(f"stage0.3 artifacts.{name} SHA-256不一致")

    try:
        addendum = addendum_path.read_text(encoding="utf-8")
    except OSError as error:
        failures.append(str(error))
        addendum = ""
    required_text = (
        "`version` 固定为 `0x01`",
        "`GET_PARAM=0x13`",
        "`DUPLICATE_TRANSACTION_CONFLICT`",
        "固定为 500 ms",
        "abs(wz_applied) > w_epsilon",
    )
    for text in required_text:
        if text not in addendum:
            failures.append(f"wire addendum缺少签署条款: {text}")

    validate_golden_frames(golden_path, failures)


def validate_release(
    stage02_path: pathlib.Path,
    stage03_path: pathlib.Path,
    prerequisite_path: pathlib.Path,
    repository: pathlib.Path,
    addendum_path: pathlib.Path,
    golden_path: pathlib.Path,
) -> Dict[str, Any]:
    failures: List[str] = []
    loaded = {}
    for name, path in (
        ("stage02", stage02_path),
        ("stage03", stage03_path),
        ("prerequisite", prerequisite_path),
    ):
        try:
            loaded[name] = load_object(path)
        except (OSError, ValueError, json.JSONDecodeError) as error:
            return {"result": "FAIL", "failures": [str(error)]}

    stage02 = loaded["stage02"]
    stage03 = loaded["stage03"]
    prerequisite = loaded["prerequisite"]
    validate_stage02(stage02, prerequisite, repository, failures)
    validate_stage03(
        stage03,
        prerequisite,
        repository,
        addendum_path,
        golden_path,
        failures,
    )

    if prerequisite.get("schema") != (
        "washbot.protocol44.prerequisite_acceptance.v1"
    ):
        failures.append("prerequisite schema无效")
    stage_status = prerequisite.get("stage_status")
    if stage_status != {"0.1": "PASS", "0.2": "PASS", "0.3": "PASS"}:
        failures.append("prerequisite步骤0.1/0.2/0.3必须全部PASS")
    if prerequisite.get("stage0_release") != "GO":
        failures.append("步骤0.1/0.2/0.3签署后stage0_release必须为GO")

    summary = prerequisite.get("capability_summary")
    if summary != {"PASS": 25, "FAIL": 0, "NOT_TESTED": 0}:
        failures.append("prerequisite能力汇总必须为25/0/0")
    capabilities = prerequisite.get("capabilities")
    if not isinstance(capabilities, list):
        failures.append("prerequisite.capabilities必须是array")
        capabilities = []
    if any(
        not isinstance(item, dict) or item.get("status") != "PASS"
        for item in capabilities
    ):
        failures.append("所有前置能力必须为PASS")

    stage02_binding = prerequisite.get("stage02_acceptance")
    if not isinstance(stage02_binding, dict):
        failures.append("prerequisite.stage02_acceptance必须是object")
        stage02_binding = {}
    try:
        stage02_sha = sha256_file(stage02_path)
    except OSError as error:
        failures.append(str(error))
        stage02_sha = ""
    if stage02_binding.get("sha256") != stage02_sha:
        failures.append("prerequisite步骤0.2验收SHA-256不一致")

    stage03_binding = prerequisite.get("stage03_acceptance")
    if not isinstance(stage03_binding, dict):
        failures.append("prerequisite.stage03_acceptance必须是object")
        stage03_binding = {}
    try:
        stage03_sha = sha256_file(stage03_path)
    except OSError as error:
        failures.append(str(error))
        stage03_sha = ""
    if stage03_binding.get("sha256") != stage03_sha:
        failures.append("prerequisite步骤0.3验收SHA-256不一致")

    safety_lock = prerequisite.get("safety_lock")
    if not isinstance(safety_lock, dict):
        failures.append("prerequisite.safety_lock必须是object")
        safety_lock = {}
    if any(
        safety_lock.get(name) is not False
        for name in (
            "final_motion_chain_ready",
            "motion_gate_output_enabled",
            "base_driver_subscribes_cmd_vel_final",
            "nav2_autostart",
        )
    ):
        failures.append("阶段0 GO后真实运动链锁仍必须保持false")
    if safety_lock.get("offline_protocol44_development_allowed") is not True:
        failures.append("阶段0 GO必须明确允许离线Protocol 4.4开发")
    if safety_lock.get("protocol44_real_motion_allowed") is not False:
        failures.append("阶段0 GO不得直接允许Protocol 4.4真实运动")

    return {
        "schema": "washbot.protocol44.prerequisite-stage0-check.v1",
        "result": "PASS" if not failures else "FAIL",
        "stage02_acceptance_file": str(stage02_path),
        "stage03_acceptance_file": str(stage03_path),
        "prerequisite_file": str(prerequisite_path),
        "wire_addendum_file": str(addendum_path),
        "golden_frames_file": str(golden_path),
        "golden_vector_count": len(EXPECTED_VECTOR_TYPES),
        "stage0_release": prerequisite.get("stage0_release"),
        "real_motion_allowed": safety_lock.get(
            "protocol44_real_motion_allowed"
        ),
        "failures": failures,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage02", type=pathlib.Path, required=True)
    parser.add_argument("--stage03", type=pathlib.Path, required=True)
    parser.add_argument("--prerequisite", type=pathlib.Path, required=True)
    parser.add_argument("--repository", type=pathlib.Path, required=True)
    parser.add_argument("--addendum", type=pathlib.Path, required=True)
    parser.add_argument("--golden", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    report = validate_release(
        args.stage02.expanduser().resolve(),
        args.stage03.expanduser().resolve(),
        args.prerequisite.expanduser().resolve(),
        args.repository.expanduser().resolve(),
        args.addendum.expanduser().resolve(),
        args.golden.expanduser().resolve(),
    )
    rendered = json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True)
    print(rendered)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered + "\n", encoding="utf-8")
    if report["result"] == "PASS":
        print("PROTOCOL44_STAGE0_PREREQUISITE=PASS")
        return 0
    for failure in report["failures"]:
        print(f"[拒绝] {failure}")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
