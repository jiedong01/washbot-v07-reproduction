#!/usr/bin/env python3
"""Run deterministic Protocol 4.4 fake-lower contract scenarios."""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import importlib.util
import json
import pathlib
import re
import struct
import sys
import traceback
from importlib.machinery import SourceFileLoader
from typing import Callable, Dict, List, Optional, Sequence


REQUIREMENT_COVERAGE = {
    "wire_version_crc": ["crc_error", "wrong_version"],
    "independent_sequence_and_wrap": ["sequence_duplicate_old_wrap"],
    "session_takeover_and_retirement": ["wrong_session", "upper_restart"],
    "boot_change_recovery": ["lower_restart"],
    "control_modes": ["new_session_requires_stop", "test_protocol44_control_mode"],
    "ros_watchdog": ["test_protocol44_session"],
    "lower_valid_ms_watchdog": ["watchdog_and_hard_timeout"],
    "communication_hard_timeout": ["watchdog_and_hard_timeout"],
    "warning_speed_limit": ["ultrasonic_warning"],
    "hard_stop": ["ultrasonic_hard_stop"],
    "active_mask_and_fault": ["ultrasonic_active_fault"],
    "advanced_recovery": ["ultrasonic_recovery"],
    "set_param": [
        "maintenance_invalid_writes",
        "maintenance_motion_reject",
        "maintenance_flash_failure",
        "test_protocol44_maintenance",
    ],
    "param_report": [
        "maintenance_ack_drop_retry",
        "maintenance_persist_reboot",
    ],
    "clear_fault": ["clear_fault_boundary", "clear_fault_unclearable"],
    "maintenance_idempotence": [
        "maintenance_ack_drop_retry",
        "maintenance_persist_ack_drop_retry",
        "maintenance_duplicate_conflict",
    ],
    "flash_persistence": [
        "maintenance_volatile_reboot",
        "maintenance_persist_reboot",
        "maintenance_power_loss",
        "maintenance_flash_bank_fallback",
    ],
    "diagnostics": ["unique_diagnostic_reasons", "test_protocol4"],
    "network_loss_delay_reorder": ["protocol44_network_fault_proxy_self_test"],
    "base_command_chain": ["test_protocol44_session", "test_protocol44_control_mode"],
    "product_evidence": ["protocol44_acceptance_check"],
    "physical_estop_interlock": ["protocol44_prerequisite_check"],
}


def load_fake_module():
    candidates = (
        pathlib.Path(__file__).with_name("fake_mcu_protocol4.py"),
        pathlib.Path(__file__).with_name("fake_mcu_protocol4"),
    )
    path = next((candidate for candidate in candidates if candidate.is_file()), None)
    if path is None:
        raise RuntimeError("fake_mcu_protocol4 executable not found")
    loader = SourceFileLoader("protocol44_fake_lower", str(path))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    if spec is None:
        raise RuntimeError(f"cannot load fake MCU module: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    loader.exec_module(module)
    return module


FAKE = load_fake_module()


def make_controller(*extra: str):
    args = FAKE.build_argument_parser().parse_args(["--transport", "udp", *extra])
    controller = FAKE.FakeLowerController(args)
    controller.boot_time = 0.0
    controller.last_integration_time = 0.0
    return controller


def command(
    session: int,
    sequence: int,
    mode: int = FAKE.MODE_STOP,
    vx_mm_s: int = 0,
    wz_mrad_s: int = 0,
    valid_ms: int = 100,
):
    payload = struct.pack(
        FAKE.CMD_FORMAT,
        session,
        vx_mm_s,
        wz_mrad_s,
        valid_ms,
        mode,
        FAKE.FLAG_COMMAND_VALID | FAKE.FLAG_ACTIVE_BRAKE_REQUEST,
    )
    return FAKE.Frame(FAKE.TYPE_CMD_VEL, sequence, payload)


def establish(controller, session: int = 0x1234, sequence: int = 1, now: float = 0.0):
    controller.handle_frame(command(session, sequence), now)
    if controller.session_id != session or not controller.session_stop_established:
        raise AssertionError("STOP did not establish the requested session")


def decoded_responses(controller) -> List[object]:
    stats = FAKE.ParserStats()
    frames = [FAKE.decode_datagram(item, stats) for item in controller.pending_responses]
    controller.pending_responses.clear()
    if any(item is None for item in frames):
        raise AssertionError("fake generated an invalid maintenance response")
    return frames


def maintenance_frame(
    message_type: int,
    transaction_id: int,
    *,
    param_id: int = 0x0011,
    persist: int = 0,
    value: int = 190,
    fault_mask: int = FAKE.STATUS_LEFT_DRIVER_FAULT,
):
    if message_type == FAKE.TYPE_GET_PARAM:
        payload = struct.pack(FAKE.GET_PARAM_FORMAT, transaction_id, param_id)
    elif message_type == FAKE.TYPE_SET_PARAM:
        payload = struct.pack(
            FAKE.SET_PARAM_FORMAT,
            transaction_id,
            param_id,
            1,
            persist,
            value,
        )
    else:
        payload = struct.pack(
            FAKE.CLEAR_FAULT_FORMAT,
            fault_mask,
            0xA55A,
        )
    return FAKE.Frame(message_type, transaction_id, payload)


def maintenance_response_values(frame: object) -> tuple[int, int, int, int, int]:
    return struct.unpack(FAKE.MAINTENANCE_RESPONSE_FORMAT, frame.payload)


def scenario_crc_error() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    deadline = controller.command_deadline
    packet = bytearray(FAKE.encode_frame(FAKE.TYPE_CMD_VEL, 2, command(0x1234, 2).payload))
    packet[-1] ^= 1
    stats = FAKE.ParserStats()
    frame = FAKE.decode_datagram(bytes(packet), stats)
    return {
        "pass": (
            frame is None
            and stats.crc_errors == 1
            and controller.command_deadline == deadline
        ),
        "details": {
            "crc_errors": stats.crc_errors,
            "lease_unchanged": controller.command_deadline == deadline,
        },
    }


def scenario_wrong_version() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    deadline = controller.command_deadline
    packet = bytearray(FAKE.encode_frame(FAKE.TYPE_CMD_VEL, 2, command(0x1234, 2).payload))
    packet[2] = 0x44
    packet[-2:] = struct.pack("<H", FAKE.crc16_modbus(packet[:-2]))
    stats = FAKE.ParserStats()
    frame = FAKE.decode_datagram(bytes(packet), stats)
    return {
        "pass": (
            frame is None
            and stats.version_errors == 1
            and controller.command_deadline == deadline
        ),
        "details": {
            "version_errors": stats.version_errors,
            "lease_unchanged": controller.command_deadline == deadline,
        },
    }


def scenario_wrong_session() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    deadline = controller.command_deadline
    controller.handle_frame(command(0x4321, 2, FAKE.MODE_VELOCITY, 100), 0.05)
    return {
        "pass": (
            controller.session_id == 0x1234
            and controller.command_deadline == deadline
            and controller.actual_vx_m_s == 0.0
        ),
        "details": {
            "session_errors": controller.runtime.session_errors,
            "active_session": controller.session_id,
        },
    }


def scenario_sequence_wrap() -> Dict[str, object]:
    controller = make_controller()
    establish(controller, sequence=0xFFFE)
    controller.handle_frame(command(0x1234, 0xFFFF), 0.01)
    controller.handle_frame(command(0x1234, 0), 0.02)
    deadline = controller.command_deadline
    controller.handle_frame(command(0x1234, 0), 0.03)
    controller.handle_frame(command(0x1234, 0xFFFF), 0.04)
    return {
        "pass": (
            controller.runtime.valid_cmd_frames == 3
            and controller.sequence_stats.duplicates == 1
            and controller.sequence_stats.old_frames == 1
            and controller.command_deadline == deadline
        ),
        "details": dataclasses.asdict(controller.sequence_stats),
    }


def scenario_new_session_requires_stop() -> Dict[str, object]:
    controller = make_controller()
    controller.handle_frame(command(0x1234, 1, FAKE.MODE_VELOCITY, 100), 0.0)
    rejected = controller.session_id == 0x1234 and controller.runtime.valid_cmd_frames == 0
    controller.handle_frame(command(0x1234, 1), 0.01)
    return {
        "pass": (
            rejected
            and controller.session_stop_established
            and controller.actual_vx_m_s == 0.0
        ),
        "details": {
            "session_errors": controller.runtime.session_errors,
            "valid_cmd_frames": controller.runtime.valid_cmd_frames,
        },
    }


def scenario_watchdogs() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    controller.handle_frame(command(0x1234, 2, FAKE.MODE_VELOCITY, 100), 0.05)
    deadline = controller.command_deadline
    controller.handle_frame(command(0x1234, 2, FAKE.MODE_VELOCITY, 100), 0.12)
    duplicate_did_not_refresh = controller.command_deadline == deadline
    controller.check_command_watchdog(0.16)
    controller.check_command_watchdog(0.56)
    controller.handle_frame(command(0x1234, 3, FAKE.MODE_VELOCITY, 100), 0.57)
    velocity_rejected = controller.actual_vx_m_s == 0.0 and controller.hard_timeout_active
    controller.handle_frame(command(0x1234, 3), 0.58)
    return {
        "pass": (
            duplicate_did_not_refresh
            and controller.runtime.watchdog_trips == 1
            and controller.runtime.hard_timeout_trips == 1
            and controller.runtime.hard_timeout_rejections == 1
            and velocity_rejected
            and not controller.hard_timeout_active
            and controller.actual_vx_m_s == 0.0
        ),
        "details": {
            "valid_ms_watchdog_trips": controller.runtime.watchdog_trips,
            "hard_timeout_trips": controller.runtime.hard_timeout_trips,
            "hard_timeout_rejections": controller.runtime.hard_timeout_rejections,
        },
    }


def scenario_upper_restart() -> Dict[str, object]:
    controller = make_controller()
    establish(controller, session=0x1111)
    controller.handle_frame(command(0x1111, 2, FAKE.MODE_VELOCITY, 100), 0.01)
    controller.check_command_watchdog(0.12)
    controller.handle_frame(command(0x2222, 10), 0.13)
    controller.handle_frame(command(0x1111, 3, FAKE.MODE_VELOCITY, 100), 0.14)
    return {
        "pass": (
            controller.session_id == 0x2222
            and 0x1111 in controller.retired_sessions
            and controller.actual_vx_m_s == 0.0
        ),
        "details": {
            "active_session": controller.session_id,
            "retired_sessions": sorted(controller.retired_sessions),
        },
    }


def scenario_lower_restart() -> Dict[str, object]:
    controller = make_controller()
    establish(controller, session=0x1111)
    controller.handle_frame(command(0x1111, 2, FAKE.MODE_VELOCITY, 100), 0.01)
    controller.reboot(0.02)
    controller.handle_frame(command(0x1111, 3, FAKE.MODE_VELOCITY, 100), 0.03)
    controller.handle_frame(command(0x2222, 4, FAKE.MODE_VELOCITY, 100), 0.04)
    controller.handle_frame(command(0x2222, 4), 0.05)
    return {
        "pass": (
            controller.boot_id == 2
            and controller.session_id == 0x2222
            and controller.session_stop_established
            and controller.actual_vx_m_s == 0.0
            and 0x1111 in controller.retired_sessions
        ),
        "details": {
            "boot_id": controller.boot_id,
            "session_errors": controller.runtime.session_errors,
        },
    }


def ultrasonic_values(scenario: str, now: float = 1.0, *extra: str):
    controller = make_controller("--protocol44-scenario", scenario, *extra)
    values = struct.unpack(FAKE.ULTRASONIC_STATE_FORMAT, controller.ultrasonic_state_payload(now))
    return controller, values


def scenario_ultrasonic_warning() -> Dict[str, object]:
    controller, values = ultrasonic_values("warning")
    return {
        "pass": (
            values[7] != 0
            and values[8] == 0
            and values[9] == 0
            and values[11] == FAKE.SAFETY_SPEED_LIMITED
            and all(value > 0 for value in values[12:15])
            and controller.status_flags & FAKE.STATUS_ULTRASONIC_LIMITED
        ),
        "details": {"warning_mask": values[7], "limits": list(values[12:15])},
    }


def scenario_ultrasonic_hard_stop() -> Dict[str, object]:
    controller, values = ultrasonic_values("hard_stop")
    return {
        "pass": (
            values[9] == 0x08
            and values[11] == FAKE.SAFETY_OBSTACLE_STOP
            and values[12:15] == (0, 0, 0)
        ),
        "details": {"hard_stop_mask": values[9], "safety_state": values[11]},
    }


def scenario_ultrasonic_active_fault() -> Dict[str, object]:
    controller, values = ultrasonic_values("active_fault")
    return {
        "pass": (
            values[5] == 0x0E
            and values[6] & 1
            and values[10] == 1
            and values[11] == FAKE.SAFETY_FAULT_STOP
        ),
        "details": {
            "valid_mask": values[5],
            "active_mask": values[6],
            "fault_mask": values[10],
        },
    }


def scenario_ultrasonic_recovery() -> Dict[str, object]:
    controller = make_controller(
        "--protocol44-scenario",
        "hard_stop",
        "--protocol44-recover-after",
        "0.5",
    )
    establish(controller)
    controller.handle_frame(command(0x1234, 2, FAKE.MODE_VELOCITY, 100), 0.1)
    controller.ultrasonic_state_payload(0.2)
    protected_zero = controller.actual_vx_m_s == 0.0 and controller.protocol44_rearm_required
    controller.ultrasonic_state_payload(0.6)
    still_zero = controller.actual_vx_m_s == 0.0
    controller.handle_frame(command(0x1234, 3), 0.61)
    controller.handle_frame(command(0x1234, 4, FAKE.MODE_VELOCITY, 100), 0.62)
    return {
        "pass": protected_zero and still_zero and controller.actual_vx_m_s == 0.1,
        "details": {"protected_zero": protected_zero, "new_velocity_required": True},
    }


def scenario_maintenance_drop() -> Dict[str, object]:
    controller = make_controller("--maintenance-fault", "drop_first")
    establish(controller)
    frame = maintenance_frame(FAKE.TYPE_GET_PARAM, 2)
    controller.handle_frame(frame, 0.1)
    first_dropped = controller.pending_responses == []
    controller.handle_frame(frame, 0.2)
    responses = decoded_responses(controller)
    return {
        "pass": (
            first_dropped
            and len(responses) == 2
            and controller.runtime.maintenance_replays == 1
        ),
        "details": {
            "dropped": controller.runtime.maintenance_response_drops,
            "replays": controller.runtime.maintenance_replays,
        },
    }


def scenario_maintenance_duplicate() -> Dict[str, object]:
    controller = make_controller("--maintenance-fault", "duplicate_first")
    establish(controller)
    controller.handle_frame(maintenance_frame(FAKE.TYPE_GET_PARAM, 2), 0.1)
    responses = decoded_responses(controller)
    return {
        "pass": len(responses) == 4 and controller.runtime.maintenance_response_duplicates == 2,
        "details": {"response_count": len(responses)},
    }


def scenario_persistent_retry_single_write() -> Dict[str, object]:
    controller = make_controller("--maintenance-fault", "drop_first")
    establish(controller)
    frame = maintenance_frame(FAKE.TYPE_SET_PARAM, 2, persist=1)
    controller.handle_frame(frame, 0.1)
    first_dropped = controller.pending_responses == []
    writes_after_first = controller.runtime.flash_committed_writes
    version_after_first = controller.parameter_version
    controller.handle_frame(frame, 0.2)
    responses = decoded_responses(controller)
    return {
        "pass": (
            first_dropped
            and len(responses) == 1
            and responses[0].message_type == FAKE.TYPE_ACK
            and controller.runtime.maintenance_replays == 1
            and writes_after_first == 1
            and controller.runtime.flash_committed_writes == 1
            and version_after_first == 2
            and controller.parameter_version == 2
        ),
        "details": {
            "replays": controller.runtime.maintenance_replays,
            "committed_writes": controller.runtime.flash_committed_writes,
            "parameter_version": controller.parameter_version,
        },
    }


def scenario_maintenance_nack() -> Dict[str, object]:
    controller = make_controller("--maintenance-fault", "nack_first")
    establish(controller)
    version = controller.parameter_version
    controller.handle_frame(maintenance_frame(FAKE.TYPE_SET_PARAM, 2), 0.1)
    response = decoded_responses(controller)[0]
    values = struct.unpack(FAKE.MAINTENANCE_RESPONSE_FORMAT, response.payload)
    return {
        "pass": (
            response.message_type == FAKE.TYPE_NACK
            and values[3] == FAKE.ERROR_INTERNAL
            and controller.parameter_version == version
        ),
        "details": {"error_code": values[3], "parameter_version": controller.parameter_version},
    }


def scenario_flash_failure() -> Dict[str, object]:
    controller = make_controller("--maintenance-fault", "flash_failure")
    establish(controller)
    original = controller.persisted_parameters[0x0011]
    version = controller.parameter_version
    controller.handle_frame(maintenance_frame(FAKE.TYPE_SET_PARAM, 2, persist=1), 0.1)
    response = decoded_responses(controller)[0]
    return {
        "pass": (
            response.message_type == FAKE.TYPE_NACK
            and controller.persisted_parameters[0x0011] == original
            and controller.parameter_version == version
        ),
        "details": {
            "flash_failures": controller.runtime.flash_failures,
            "persisted_value": controller.persisted_parameters[0x0011],
        },
    }


def scenario_power_loss() -> Dict[str, object]:
    controller = make_controller("--maintenance-fault", "power_loss")
    establish(controller)
    original = controller.persisted_parameters[0x0011]
    controller.handle_frame(maintenance_frame(FAKE.TYPE_SET_PARAM, 2, persist=1), 0.1)
    decoded_responses(controller)
    scheduled = controller.scheduled_reboot_at is not None
    controller.reboot(0.11)
    return {
        "pass": (
            scheduled
            and controller.parameters[0x0011] == original
            and controller.runtime.simulated_power_losses == 1
        ),
        "details": {
            "scheduled_reboot": scheduled,
            "loaded_value": controller.parameters[0x0011],
        },
    }


def scenario_volatile_reboot() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    original = controller.parameters[0x0011]
    controller.handle_frame(
        maintenance_frame(FAKE.TYPE_SET_PARAM, 2, value=190), 0.1
    )
    response = decoded_responses(controller)[0]
    changed_version = controller.parameter_version
    controller.reboot(0.2)
    return {
        "pass": (
            response.message_type == FAKE.TYPE_ACK
            and changed_version == 2
            and controller.parameters[0x0011] == original
            and controller.parameter_version == 1
            and controller.parameter_sources[0x0011] == 1
            and controller.runtime.flash_committed_writes == 0
        ),
        "details": {
            "runtime_version": changed_version,
            "reboot_version": controller.parameter_version,
            "reboot_value": controller.parameters[0x0011],
            "committed_writes": controller.runtime.flash_committed_writes,
        },
    }


def scenario_persistent_reboot() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    controller.handle_frame(
        maintenance_frame(
            FAKE.TYPE_SET_PARAM, 2, persist=1, value=190
        ),
        0.1,
    )
    response = decoded_responses(controller)[0]
    snapshot = controller.flash_snapshot()
    controller.reboot(0.2)
    return {
        "pass": (
            response.message_type == FAKE.TYPE_ACK
            and controller.parameters[0x0011] == 190
            and controller.parameter_version == 2
            and controller.parameter_sources[0x0011] == 1
            and controller.runtime.flash_write_attempts == 1
            and controller.runtime.flash_committed_writes == 1
        ),
        "details": {
            "reboot_value": controller.parameters[0x0011],
            "reboot_version": controller.parameter_version,
            "source": controller.parameter_sources[0x0011],
            "flash": snapshot,
        },
    }


def scenario_duplicate_conflict() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    controller.handle_frame(
        maintenance_frame(FAKE.TYPE_GET_PARAM, 2), 0.1
    )
    decoded_responses(controller)
    version = controller.parameter_version
    controller.handle_frame(
        maintenance_frame(FAKE.TYPE_GET_PARAM, 2, param_id=0x0012),
        0.2,
    )
    response = decoded_responses(controller)[0]
    values = maintenance_response_values(response)
    return {
        "pass": (
            response.message_type == FAKE.TYPE_NACK
            and values[3] == FAKE.ERROR_DUPLICATE_TRANSACTION_CONFLICT
            and controller.parameter_version == version
            and controller.runtime.flash_committed_writes == 0
        ),
        "details": {
            "error_code": values[3],
            "parameter_version": controller.parameter_version,
        },
    }


def scenario_invalid_writes() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    cases = (
        (maintenance_frame(FAKE.TYPE_SET_PARAM, 2, persist=2), 0.1),
        (maintenance_frame(FAKE.TYPE_SET_PARAM, 3, value=10), 0.2),
        (
            maintenance_frame(
                FAKE.TYPE_SET_PARAM, 4, param_id=0x7777, value=100
            ),
            0.3,
        ),
    )
    errors = []
    for frame, now in cases:
        controller.handle_frame(frame, now)
        response = decoded_responses(controller)[0]
        errors.append(maintenance_response_values(response)[3])
    expected = [
        FAKE.ERROR_INVALID_PERSIST_FLAG,
        FAKE.ERROR_VALUE_OUT_OF_RANGE,
        FAKE.ERROR_PARAM_NOT_FOUND,
    ]
    return {
        "pass": (
            errors == expected
            and controller.parameter_version == 1
            and controller.runtime.flash_write_attempts == 0
        ),
        "details": {
            "error_codes": errors,
            "parameter_version": controller.parameter_version,
        },
    }


def scenario_motion_rejects_write() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    controller.handle_frame(
        command(0x1234, 2, FAKE.MODE_VELOCITY, 100), 0.05
    )
    controller.handle_frame(
        maintenance_frame(FAKE.TYPE_SET_PARAM, 2, persist=1), 0.1
    )
    response = decoded_responses(controller)[0]
    values = maintenance_response_values(response)
    return {
        "pass": (
            response.message_type == FAKE.TYPE_NACK
            and values[3] == FAKE.ERROR_ROBOT_NOT_STOPPED
            and controller.parameter_version == 1
            and controller.runtime.flash_write_attempts == 0
        ),
        "details": {
            "error_code": values[3],
            "actual_vx_m_s": controller.actual_vx_m_s,
        },
    }


def scenario_flash_bank_fallback() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    for transaction_id, value in ((2, 175), (3, 180)):
        controller.handle_frame(
            maintenance_frame(
                FAKE.TYPE_SET_PARAM,
                transaction_id,
                persist=1,
                value=value,
            ),
            0.1 * transaction_id,
        )
        decoded_responses(controller)
    latest = controller.active_flash_bank
    controller.corrupt_flash_bank(latest, "crc")
    controller.reboot(0.4)
    fallback_value = controller.parameters[0x0011]
    fallback_source = controller.parameter_sources[0x0011]
    fallback_bank = controller.active_flash_bank
    controller.corrupt_flash_bank(fallback_bank, "structure")
    controller.reboot(0.5)
    return {
        "pass": (
            fallback_value == 175
            and fallback_source == 1
            and controller.parameters[0x0011]
            == FAKE.PARAMETER_DEFAULTS[0x0011]
            and controller.parameter_sources[0x0011] == 0
            and controller.runtime.flash_fallbacks == 1
            and controller.runtime.flash_default_fallbacks == 1
        ),
        "details": {
            "latest_corrupted_bank": latest,
            "fallback_bank": fallback_bank,
            "fallback_value": fallback_value,
            "default_value": controller.parameters[0x0011],
            "flash": controller.flash_snapshot(),
        },
    }


def scenario_clear_unclearable_conditions() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    results = []
    for transaction_id, mask in (
        (2, FAKE.STATUS_ESTOP_ACTIVE),
        (3, FAKE.STATUS_ULTRASONIC_STOP),
    ):
        controller.status_flags |= mask
        controller.handle_frame(
            maintenance_frame(
                FAKE.TYPE_CLEAR_FAULT,
                transaction_id,
                fault_mask=mask,
            ),
            0.1 * transaction_id,
        )
        response = decoded_responses(controller)[0]
        values = maintenance_response_values(response)
        results.append(
            response.message_type == FAKE.TYPE_NACK
            and values[3] == FAKE.ERROR_FAULT_CONDITION_ACTIVE
            and bool(controller.status_flags & mask)
        )
    return {
        "pass": all(results),
        "details": {
            "estop_result": "NACK",
            "obstacle_result": "NACK",
            "conditions_remain_active": all(results),
        },
    }


def scenario_clear_fault_boundary() -> Dict[str, object]:
    controller = make_controller()
    establish(controller)
    controller.inject_fault("left_driver_fault")
    controller.handle_frame(maintenance_frame(FAKE.TYPE_CLEAR_FAULT, 2), 0.1)
    active_response = decoded_responses(controller)[0]
    controller.recover_fault_condition()
    controller.handle_frame(maintenance_frame(FAKE.TYPE_CLEAR_FAULT, 3), 0.2)
    recovered_response = decoded_responses(controller)[0]
    return {
        "pass": (
            active_response.message_type == FAKE.TYPE_NACK
            and recovered_response.message_type == FAKE.TYPE_ACK
            and not controller.fault_active
        ),
        "details": {"active_condition_result": "NACK", "recovered_condition_result": "ACK"},
    }


SCENARIOS: Dict[str, tuple[str, Callable[[], Dict[str, object]]]] = {
    "crc_error": ("invalid_crc_does_not_refresh_watchdog", scenario_crc_error),
    "wrong_version": ("invalid_version_does_not_refresh_watchdog", scenario_wrong_version),
    "wrong_session": ("wrong_session_does_not_restore_motion", scenario_wrong_session),
    "sequence_duplicate_old_wrap": ("sequence_modulo_gate", scenario_sequence_wrap),
    "new_session_requires_stop": ("new_session_stop_first", scenario_new_session_requires_stop),
    "watchdog_and_hard_timeout": ("hard_timeout_stop_rearm", scenario_watchdogs),
    "upper_restart": ("retired_upper_session_rejected", scenario_upper_restart),
    "lower_restart": ("boot_change_new_session_stop", scenario_lower_restart),
    "ultrasonic_warning": ("warning_speed_limit_semantics", scenario_ultrasonic_warning),
    "ultrasonic_hard_stop": ("hard_stop_all_direction_semantics", scenario_ultrasonic_hard_stop),
    "ultrasonic_active_fault": ("active_fault_fail_closed", scenario_ultrasonic_active_fault),
    "ultrasonic_recovery": ("recovery_requires_new_command", scenario_ultrasonic_recovery),
    "maintenance_ack_drop_retry": ("ack_loss_idempotent_retry", scenario_maintenance_drop),
    "maintenance_ack_duplicate": (
        "duplicate_response_no_reexecution",
        scenario_maintenance_duplicate,
    ),
    "maintenance_persist_ack_drop_retry": (
        "persistent_retry_commits_exactly_once",
        scenario_persistent_retry_single_write,
    ),
    "maintenance_nack": ("nack_no_parameter_change", scenario_maintenance_nack),
    "maintenance_flash_failure": ("flash_failure_no_commit", scenario_flash_failure),
    "maintenance_power_loss": ("power_loss_torn_write_rejected", scenario_power_loss),
    "maintenance_volatile_reboot": (
        "volatile_write_reverts_after_reboot",
        scenario_volatile_reboot,
    ),
    "maintenance_persist_reboot": (
        "persistent_write_survives_reboot",
        scenario_persistent_reboot,
    ),
    "maintenance_duplicate_conflict": (
        "conflicting_duplicate_rejected_without_change",
        scenario_duplicate_conflict,
    ),
    "maintenance_invalid_writes": (
        "invalid_write_errors_preserve_version",
        scenario_invalid_writes,
    ),
    "maintenance_motion_reject": (
        "moving_robot_rejects_maintenance_write",
        scenario_motion_rejects_write,
    ),
    "maintenance_flash_bank_fallback": (
        "flash_crc_backup_then_default_fallback",
        scenario_flash_bank_fallback,
    ),
    "clear_fault_boundary": ("clear_only_after_condition_recovers", scenario_clear_fault_boundary),
    "clear_fault_unclearable": (
        "estop_and_obstacle_are_not_communication_clearable",
        scenario_clear_unclearable_conditions,
    ),
}


def sha256_file(path: pathlib.Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def resolve_tool_path(directory: pathlib.Path, source_name: str) -> pathlib.Path:
    source_path = directory / source_name
    installed_path = directory / pathlib.Path(source_name).stem
    return source_path if source_path.is_file() else installed_path


def content_hash(report: Dict[str, object]) -> str:
    payload = dict(report)
    payload.pop("content_sha256", None)
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def run_scenarios() -> Dict[str, Dict[str, object]]:
    results: Dict[str, Dict[str, object]] = {}
    for name, (reason, function) in SCENARIOS.items():
        try:
            result = function()
            passed = bool(result.pop("pass"))
            results[name] = {
                "result": "PASS" if passed else "FAIL",
                "reason": reason,
                **result,
            }
        except Exception as error:  # evidence must preserve the failing branch
            results[name] = {
                "result": "FAIL",
                "reason": reason,
                "error": str(error),
                "traceback": traceback.format_exc(),
            }
    reasons = [str(item["reason"]) for item in results.values()]
    results["unique_diagnostic_reasons"] = {
        "result": "PASS" if len(reasons) == len(set(reasons)) else "FAIL",
        "reason": "diagnostic_reason_contract",
        "details": {"reason_count": len(reasons), "unique_count": len(set(reasons))},
    }
    return results


def build_report(args: argparse.Namespace) -> Dict[str, object]:
    scenarios = run_scenarios()
    sources = {}
    tools_directory = pathlib.Path(__file__).resolve().parent
    for name in ("fake_mcu_protocol4.py", "protocol44_fake_probe.py"):
        path = resolve_tool_path(tools_directory, name)
        sources[name] = sha256_file(path)
    passed = all(item.get("result") == "PASS" for item in scenarios.values())
    report: Dict[str, object] = {
        "schema": "washbot.protocol44.fake-probe.v1",
        "result": "PASS" if passed else "FAIL",
        "software_git_sha": args.software_git_sha,
        "software_worktree_dirty": args.software_worktree_dirty == "true",
        "source_directory_is_git_repository": False,
        "real_hardware": False,
        "real_motion": False,
        "loopback_only": True,
        "ros_domain_id": args.ros_domain_id,
        "parameters": {
            "wire_version": "0x01",
            "valid_ms": 100,
            "hard_timeout_ms": 500,
            "maintenance_parameter_id": "0x0011",
        },
        "source_sha256": sources,
        "scenarios": scenarios,
        "requirement_coverage": REQUIREMENT_COVERAGE,
    }
    report["content_sha256"] = content_hash(report)
    return report


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=pathlib.Path)
    parser.add_argument("--software-git-sha", required=True)
    parser.add_argument(
        "--software-worktree-dirty", choices=("true", "false"), required=True
    )
    parser.add_argument("--ros-domain-id", type=int, default=148)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if not re.fullmatch(r"[0-9a-fA-F]{40}", args.software_git_sha):
        parser.error("--software-git-sha must be a 40-digit SHA")
    if not 0 <= args.ros_domain_id <= 232:
        parser.error("--ros-domain-id must be in [0, 232]")
    report = build_report(args)
    rendered = json.dumps(report, indent=2, sort_keys=True) + "\n"
    print(rendered, end="")
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered, encoding="utf-8")
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
