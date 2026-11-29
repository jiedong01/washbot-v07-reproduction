#!/usr/bin/env python3
"""Protocol 4 fake lower controller for washbot_base_driver integration tests.

The wire layout in this tool is derived from the current
washbot_base_driver/protocol4.hpp and protocol4.cpp implementation.  The
repository does not contain lower-controller behaviour for session takeover,
CMD sequence rejection, encoder scaling, or the exact valid_ms braking curve.
This test double therefore uses the following explicit, conservative policies:

* A new non-zero session is adopted only after the current command lease has
  expired, its first accepted command must be STOP, and retired sessions are
  rejected for the rest of the fake process lifetime.
* Duplicate and old CMD sequence numbers are rejected and do not refresh the
  command lease; forward jumps are accepted and counted.
* valid_ms expiry immediately zeros velocity.  A separate fixed 500 ms hard
  timeout latches until a valid STOP is accepted.
* Signed Protocol 4.4 SET/GET/CLEAR transactions are modeled with cached
  idempotent responses and in-memory persistent parameter storage.
* Wheel separation comes from the current washbot URDF default (0.30 m).
  Encoder tick scale is simulator-only and configurable because Protocol 4
  does not define ticks per metre.

No HELLO or HELLO_ACK frame is generated.
"""

import argparse
import dataclasses
import errno
import json
import logging
import math
import os
import pathlib
import select
import signal
import socket
import struct
import sys
import termios
import time
import zlib
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


HEAD = b"\xAA\x55"
VERSION = 0x01
HEADER_SIZE = 8
CRC_SIZE = 2
MAX_PAYLOAD_SIZE = 64
MAX_STREAM_BUFFER = 4096

TYPE_CMD_VEL = 0x01
TYPE_BASE_STATE = 0x02
TYPE_ULTRASONIC_STATE = 0x03
TYPE_SET_PARAM = 0x10
TYPE_PARAM_REPORT = 0x11
TYPE_CLEAR_FAULT = 0x12
TYPE_GET_PARAM = 0x13
TYPE_ACK = 0x7E
TYPE_NACK = 0x7F

MODE_STOP = 0
MODE_VELOCITY = 1
MODE_QUICK_STOP = 2
MODE_DISABLE = 3

FLAG_COMMAND_VALID = 1 << 0
FLAG_AUTONOMOUS = 1 << 1
FLAG_ACTIVE_BRAKE_REQUEST = 1 << 2
ALLOWED_COMMAND_FLAGS = (
    FLAG_COMMAND_VALID | FLAG_AUTONOMOUS | FLAG_ACTIVE_BRAKE_REQUEST
)

SAFETY_NORMAL = 0
SAFETY_SPEED_LIMITED = 1
SAFETY_OBSTACLE_STOP = 2
SAFETY_CMD_TIMEOUT_STOP = 3
SAFETY_FAULT_STOP = 4
SAFETY_DISABLED = 6

STATUS_MOTOR_ENABLED = 1 << 0
STATUS_CMD_TIMEOUT = 1 << 1
STATUS_COMM_HARD_TIMEOUT = 1 << 2
STATUS_ESTOP_ACTIVE = 1 << 3
STATUS_ULTRASONIC_LIMITED = 1 << 4
STATUS_ULTRASONIC_STOP = 1 << 5
STATUS_ULTRASONIC_FAULT = 1 << 6
STATUS_LEFT_ENCODER_FAULT = 1 << 7
STATUS_RIGHT_ENCODER_FAULT = 1 << 8
STATUS_LEFT_DRIVER_FAULT = 1 << 9
STATUS_RIGHT_DRIVER_FAULT = 1 << 10
STATUS_OVERCURRENT = 1 << 11
STATUS_UNDERVOLTAGE = 1 << 12
STATUS_OVERTEMP = 1 << 13
STATUS_ODOM_INVALID = 1 << 16
STATUS_BRAKE_ACTIVE = 1 << 17
STATUS_LOWER_RESTARTED = 1 << 18
STATUS_CONTROL_LOOP_OVERRUN = 1 << 20
STATUS_ULTRASONIC_STALE = 1 << 21
STATUS_ULTRASONIC_CROSSTALK = 1 << 22

CMD_FORMAT = "<HhhHBB"
BASE_STATE_FORMAT = "<HHHIHiii8hqqBBIH"
ULTRASONIC_STATE_FORMAT = "<I4H7B3H"
SET_PARAM_FORMAT = "<HHBBI"
GET_PARAM_FORMAT = "<HH"
CLEAR_FAULT_FORMAT = "<IH"
PARAM_REPORT_FORMAT = "<HHBBBBII"
MAINTENANCE_RESPONSE_FORMAT = "<HBBHI"

RESULT_SUCCESS = 0
RESULT_REJECTED = 1
RESULT_BUSY_RETRYABLE = 2
RESULT_FAILED_NO_CHANGE = 3

ERROR_NONE = 0x0000
ERROR_MALFORMED = 0x0002
ERROR_PARAM_NOT_FOUND = 0x0003
ERROR_VALUE_TYPE_MISMATCH = 0x0004
ERROR_VALUE_OUT_OF_RANGE = 0x0005
ERROR_INVALID_PERSIST_FLAG = 0x0006
ERROR_ROBOT_NOT_STOPPED = 0x0007
ERROR_FAULT_CONDITION_ACTIVE = 0x0008
ERROR_CONFIRM_CODE_MISMATCH = 0x0009
ERROR_FLASH_WRITE_FAILED = 0x000B
ERROR_SESSION_NOT_READY = 0x000C
ERROR_DUPLICATE_TRANSACTION_CONFLICT = 0x000D
ERROR_INTERNAL = 0x000E

PARAMETER_DEFAULTS: Dict[int, int] = {
    0x0001: 300,
    0x0002: 75000,
    0x0003: 75000,
    0x0004: 4096,
    0x0005: 4096,
    0x0006: 1000,
    0x0007: 600,
    0x0008: 800,
    0x0009: 800,
    0x000A: 1600,
    0x0010: 2000,
    0x0011: 150,
    0x0012: 120,
    0x0013: 800,
    0x0014: 150,
    0x0015: 300,
    0x0016: 100,
    0x0017: 300,
    0x0018: 400,
    0x0019: 250,
    0x001A: 300,
}

PARAMETER_RANGES: Dict[int, Tuple[int, int]] = {
    0x0001: (100, 3000),
    0x0002: (10000, 1000000),
    0x0003: (10000, 1000000),
    0x0004: (1, 10000000),
    0x0005: (1, 10000000),
    0x0006: (1, 3000),
    0x0007: (1, 10000),
    0x0008: (1, 30000),
    0x0009: (1, 30000),
    0x000A: (1, 30000),
    0x0010: (50, 10000),
    0x0011: (20, 5000),
    0x0012: (1, 2000),
    0x0013: (1, 30000),
    0x0014: (0, 5000),
    0x0015: (0, 5000),
    0x0016: (0, 3000),
    0x0017: (10, 2000),
    0x0018: (20, 5000),
    0x0019: (20, 5000),
    0x001A: (1, 10000),
}

CLEARABLE_FAULT_MASK = sum(1 << bit for bit in range(7, 14)) | (1 << 20)
FLASH_STRUCTURE_VERSION = 1

FAULT_BITS: Dict[str, int] = {
    "left_encoder_fault": STATUS_LEFT_ENCODER_FAULT,
    "right_encoder_fault": STATUS_RIGHT_ENCODER_FAULT,
    "left_driver_fault": STATUS_LEFT_DRIVER_FAULT,
    "right_driver_fault": STATUS_RIGHT_DRIVER_FAULT,
    "overcurrent": STATUS_OVERCURRENT,
    "undervoltage": STATUS_UNDERVOLTAGE,
    "overtemp": STATUS_OVERTEMP,
    "odom_invalid": STATUS_ODOM_INVALID,
    "control_loop_overrun": STATUS_CONTROL_LOOP_OVERRUN,
}

LOGGER = logging.getLogger("fake_mcu_protocol4")


def crc16_modbus(data: bytes) -> int:
    """Return CRC-16/MODBUS (init 0xffff, reflected polynomial 0xa001)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def encode_frame(message_type: int, sequence: int, payload: bytes) -> bytes:
    if len(payload) > MAX_PAYLOAD_SIZE:
        raise ValueError("Protocol 4 payload exceeds 64 bytes")
    header = struct.pack(
        "<2sBBHH",
        HEAD,
        VERSION,
        message_type & 0xFF,
        sequence & 0xFFFF,
        len(payload),
    )
    body = header + payload
    return body + struct.pack("<H", crc16_modbus(body))


@dataclasses.dataclass(frozen=True)
class Frame:
    message_type: int
    sequence: int
    payload: bytes


@dataclasses.dataclass
class ParserStats:
    rx_total_frames: int = 0
    valid_frames: int = 0
    discarded_bytes: int = 0
    version_errors: int = 0
    length_errors: int = 0
    crc_errors: int = 0


class StreamParser:
    """Incremental serial parser matching the current C++ resync behaviour."""

    def __init__(self, stats: ParserStats) -> None:
        self._buffer = bytearray()
        self.stats = stats

    def feed(self, data: bytes) -> List[Frame]:
        if data:
            self._buffer.extend(data)
        if len(self._buffer) > MAX_STREAM_BUFFER:
            excess = len(self._buffer) - MAX_STREAM_BUFFER
            del self._buffer[:excess]
            self.stats.discarded_bytes += excess

        frames: List[Frame] = []
        while True:
            head_index = self._buffer.find(HEAD)
            if head_index < 0:
                keep = 1 if self._buffer.endswith(HEAD[:1]) else 0
                discard = len(self._buffer) - keep
                if discard:
                    del self._buffer[:discard]
                    self.stats.discarded_bytes += discard
                break

            if head_index:
                del self._buffer[:head_index]
                self.stats.discarded_bytes += head_index

            if len(self._buffer) < HEADER_SIZE:
                break

            if self._buffer[2] != VERSION:
                self.stats.rx_total_frames += 1
                self.stats.version_errors += 1
                del self._buffer[0]
                self.stats.discarded_bytes += 1
                continue

            payload_length = struct.unpack_from("<H", self._buffer, 6)[0]
            if payload_length > MAX_PAYLOAD_SIZE:
                self.stats.rx_total_frames += 1
                self.stats.length_errors += 1
                del self._buffer[0]
                self.stats.discarded_bytes += 1
                continue

            frame_length = HEADER_SIZE + payload_length + CRC_SIZE
            if len(self._buffer) < frame_length:
                break

            self.stats.rx_total_frames += 1
            expected_crc = struct.unpack_from(
                "<H", self._buffer, HEADER_SIZE + payload_length
            )[0]
            actual_crc = crc16_modbus(bytes(self._buffer[: HEADER_SIZE + payload_length]))
            if expected_crc != actual_crc:
                self.stats.crc_errors += 1
                del self._buffer[0]
                self.stats.discarded_bytes += 1
                continue

            message_type = self._buffer[3]
            sequence = struct.unpack_from("<H", self._buffer, 4)[0]
            payload = bytes(self._buffer[HEADER_SIZE:HEADER_SIZE + payload_length])
            frames.append(Frame(message_type, sequence, payload))
            self.stats.valid_frames += 1
            del self._buffer[:frame_length]

        return frames


def decode_datagram(data: bytes, stats: ParserStats) -> Optional[Frame]:
    """Decode exactly one Protocol 4 frame from one UDP datagram."""
    stats.rx_total_frames += 1
    if len(data) < HEADER_SIZE + CRC_SIZE:
        stats.length_errors += 1
        return None
    if data[:2] != HEAD:
        stats.discarded_bytes += len(data)
        return None
    if data[2] != VERSION:
        stats.version_errors += 1
        return None

    payload_length = struct.unpack_from("<H", data, 6)[0]
    if payload_length > MAX_PAYLOAD_SIZE:
        stats.length_errors += 1
        return None
    if len(data) != HEADER_SIZE + payload_length + CRC_SIZE:
        stats.length_errors += 1
        return None

    expected_crc = struct.unpack_from("<H", data, HEADER_SIZE + payload_length)[0]
    if crc16_modbus(data[: HEADER_SIZE + payload_length]) != expected_crc:
        stats.crc_errors += 1
        return None

    stats.valid_frames += 1
    return Frame(data[3], struct.unpack_from("<H", data, 4)[0], data[8:-2])


@dataclasses.dataclass
class SequenceStats:
    duplicates: int = 0
    old_frames: int = 0
    forward_jumps: int = 0
    skipped_sequences: int = 0


class SequenceTracker:
    """Simulator policy mirroring the driver's uint16 half-range ordering."""

    def __init__(self, stats: SequenceStats) -> None:
        self._last: Optional[int] = None
        self.stats = stats

    def reset(self) -> None:
        self._last = None

    def accept(self, sequence: int) -> bool:
        if self._last is None:
            self._last = sequence
            return True
        delta = (sequence - self._last) & 0xFFFF
        if delta == 0:
            self.stats.duplicates += 1
            return False
        if delta >= 0x8000:
            self.stats.old_frames += 1
            return False
        if delta > 1:
            self.stats.forward_jumps += 1
            self.stats.skipped_sequences += delta - 1
        self._last = sequence
        return True


@dataclasses.dataclass
class RuntimeStats:
    valid_cmd_frames: int = 0
    command_payload_errors: int = 0
    unknown_type_frames: int = 0
    session_errors: int = 0
    session_adoptions: int = 0
    watchdog_trips: int = 0
    hard_timeout_trips: int = 0
    hard_timeout_rejections: int = 0
    base_state_sent: int = 0
    base_state_dropped: int = 0
    ultrasonic_state_sent: int = 0
    maintenance_requests: int = 0
    maintenance_responses: int = 0
    maintenance_replays: int = 0
    maintenance_response_drops: int = 0
    maintenance_response_duplicates: int = 0
    maintenance_forced_nacks: int = 0
    flash_failures: int = 0
    flash_write_attempts: int = 0
    flash_committed_writes: int = 0
    flash_fallbacks: int = 0
    flash_default_fallbacks: int = 0
    simulated_power_losses: int = 0
    tx_errors: int = 0
    unexpected_udp_peer: int = 0
    simulated_reboots: int = 0


@dataclasses.dataclass
class FlashBank:
    """One deterministic fake Flash journal bank."""

    values: Dict[int, int]
    parameter_version: int
    structure_version: int = FLASH_STRUCTURE_VERSION
    committed: bool = True
    crc32: int = 0

    def refresh_crc(self) -> None:
        self.crc32 = flash_bank_crc(
            self.values, self.parameter_version, self.structure_version
        )

    def valid(self) -> bool:
        return (
            self.committed
            and self.structure_version == FLASH_STRUCTURE_VERSION
            and self.crc32
            == flash_bank_crc(
                self.values,
                self.parameter_version,
                self.structure_version,
            )
        )


def flash_bank_crc(
    values: Dict[int, int], parameter_version: int, structure_version: int
) -> int:
    """Return the fake lower's canonical CRC32 for one Flash bank."""
    payload = bytearray(struct.pack("<II", structure_version, parameter_version))
    for param_id, value in sorted(values.items()):
        payload.extend(struct.pack("<HI", param_id, value))
    return zlib.crc32(payload) & 0xFFFFFFFF


class RateLimitedWarnings:
    def __init__(self) -> None:
        self._last: Dict[str, float] = {}

    def warning(self, key: str, now: float, message: str, *args: object) -> None:
        if now - self._last.get(key, -math.inf) >= 1.0:
            LOGGER.warning(message, *args)
            self._last[key] = now


class FakeLowerController:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.runtime = RuntimeStats()
        self.sequence_stats = SequenceStats()
        self.command_sequences = SequenceTracker(self.sequence_stats)
        self.maintenance_sequences: Dict[int, SequenceTracker] = {
            TYPE_SET_PARAM: SequenceTracker(self.sequence_stats),
            TYPE_GET_PARAM: SequenceTracker(self.sequence_stats),
            TYPE_CLEAR_FAULT: SequenceTracker(self.sequence_stats),
        }
        self.warnings = RateLimitedWarnings()

        self.boot_id = args.boot_id
        self.session_id = 0
        self.retired_sessions = set()
        self.session_stop_established = False
        self.cmd_seq_echo = 0
        self.last_valid_cmd_time: Optional[float] = None
        self.command_deadline: Optional[float] = None
        self.last_valid_ms = 0
        self.watchdog_active = False
        self.hard_timeout_active = False

        self.boot_time = time.monotonic()
        self.last_integration_time = self.boot_time
        self.x_m = 0.0
        self.y_m = 0.0
        self.yaw_rad = 0.0
        self.left_ticks_float = 0.0
        self.right_ticks_float = 0.0

        self.command_vx_m_s = 0.0
        self.command_wz_rad_s = 0.0
        self.applied_vx_m_s = 0.0
        self.applied_wz_rad_s = 0.0
        self.actual_vx_m_s = 0.0
        self.actual_wz_rad_s = 0.0
        self.control_mode = MODE_STOP
        self.safety_state = SAFETY_NORMAL
        self.status_flags = STATUS_MOTOR_ENABLED | STATUS_BRAKE_ACTIVE
        if args.protocol41_basic_odom_invalid:
            self.status_flags |= STATUS_ODOM_INVALID
        self.fault_active = False
        self.fault_condition_active = False
        self.restart_flag_until = 0.0

        default_distance_mm = int(round(args.ultrasonic_distance_m * 1000.0))
        self.ultrasonic_mm = [default_distance_mm] * 4
        for index, distance_m in args.us_distance:
            self.ultrasonic_mm[index] = int(round(distance_m * 1000.0))
        self.ultrasonic_active_mask = 0
        self.ultrasonic_stop_mask = 0
        self.ultrasonic_fault_mask = 0
        self.ultrasonic_trigger_counts = [0] * 4
        self.ultrasonic_release_counts = [0] * 4
        self.protocol43_physical_phase: Optional[str] = None
        self.protocol43_physical_frame = 0

        self.parameters = dict(PARAMETER_DEFAULTS)
        self.persisted_parameters = dict(PARAMETER_DEFAULTS)
        self.parameter_sources = {key: 0 for key in PARAMETER_DEFAULTS}
        self.parameter_version = 1
        factory_bank = FlashBank(dict(PARAMETER_DEFAULTS), 1)
        factory_bank.refresh_crc()
        self.flash_banks: Dict[str, Optional[FlashBank]] = {
            "A": factory_bank,
            "B": None,
        }
        self.active_flash_bank: Optional[str] = "A"
        self.maintenance_response_sequences = {
            TYPE_ACK: 0,
            TYPE_NACK: 0,
            TYPE_PARAM_REPORT: 0,
        }
        self.maintenance_cache: Dict[
            Tuple[int, int], Tuple[int, bytes, List[bytes]]
        ] = {}
        self.pending_responses: List[bytes] = []
        self.scheduled_reboot_at: Optional[float] = None
        self.maintenance_fault_consumed = False
        self.protocol44_rearm_required = False
        self.protocol44_scenario_was_active = False

    def flash_snapshot(self) -> Dict[str, object]:
        """Return bank metadata without exposing a mutable bank object."""
        banks: Dict[str, object] = {}
        for name, bank in self.flash_banks.items():
            if bank is None:
                banks[name] = {"present": False, "valid": False}
                continue
            banks[name] = {
                "present": True,
                "valid": bank.valid(),
                "committed": bank.committed,
                "structure_version": bank.structure_version,
                "parameter_version": bank.parameter_version,
                "crc32": bank.crc32,
                "values": {
                    f"0x{param_id:04X}": value
                    for param_id, value in sorted(bank.values.items())
                },
            }
        return {
            "active_bank": self.active_flash_bank,
            "banks": banks,
            "write_attempts": self.runtime.flash_write_attempts,
            "committed_writes": self.runtime.flash_committed_writes,
        }

    def corrupt_flash_bank(self, name: str, corruption: str = "crc") -> None:
        """Inject a deterministic CRC, structure, or commit-marker failure."""
        bank = self.flash_banks.get(name)
        if bank is None:
            raise ValueError(f"Flash bank {name} is empty")
        if corruption == "crc":
            bank.crc32 ^= 0xFFFFFFFF
        elif corruption == "structure":
            bank.structure_version += 1
        elif corruption == "commit":
            bank.committed = False
        else:
            raise ValueError(f"unsupported Flash corruption: {corruption}")

    def _stage_flash_bank(
        self,
        values: Dict[int, int],
        parameter_version: int,
        *,
        committed: bool,
    ) -> str:
        target = "B" if self.active_flash_bank == "A" else "A"
        bank = FlashBank(
            dict(values), parameter_version, committed=committed
        )
        bank.refresh_crc()
        self.flash_banks[target] = bank
        self.runtime.flash_write_attempts += 1
        if committed:
            self.runtime.flash_committed_writes += 1
            self.active_flash_bank = target
            self.persisted_parameters = dict(values)
        return target

    def _load_flash_after_reboot(self) -> None:
        valid_banks = [
            (name, bank)
            for name, bank in self.flash_banks.items()
            if bank is not None and bank.valid()
        ]
        if not valid_banks:
            self.active_flash_bank = None
            self.persisted_parameters = dict(PARAMETER_DEFAULTS)
            self.parameters = dict(PARAMETER_DEFAULTS)
            self.parameter_version = 1
            self.parameter_sources = {key: 0 for key in self.parameters}
            self.runtime.flash_default_fallbacks += 1
            return
        name, bank = max(valid_banks, key=lambda item: item[1].parameter_version)
        if self.active_flash_bank is not None and name != self.active_flash_bank:
            self.runtime.flash_fallbacks += 1
        self.active_flash_bank = name
        self.persisted_parameters = dict(bank.values)
        self.parameters = dict(bank.values)
        self.parameter_version = bank.parameter_version
        self.parameter_sources = {key: 1 for key in self.parameters}

    def lower_stamp_ms(self, now: float) -> int:
        return int(max(0.0, now - self.boot_time) * 1000.0) & 0xFFFFFFFF

    def command_age_ms(self, now: float) -> int:
        if self.last_valid_cmd_time is None:
            return 0xFFFF
        return min(0xFFFF, int(max(0.0, now - self.last_valid_cmd_time) * 1000.0))

    def session_expired(self, now: float) -> bool:
        return self.command_deadline is None or now > self.command_deadline

    def update_motion(self, now: float) -> None:
        dt = max(0.0, min(0.1, now - self.last_integration_time))
        self.last_integration_time = now
        if dt <= 0.0:
            return

        # Protocol 4.1 basic-motion regression must mirror the current STM32:
        # wheel velocity feedback is available while pose/ticks remain invalid
        # and frozen.  This is deliberately not treated as a fault stop.
        if self.args.protocol41_basic_odom_invalid:
            return

        vx = self.actual_vx_m_s
        wz = self.actual_wz_rad_s
        self.x_m += vx * math.cos(self.yaw_rad) * dt
        self.y_m += vx * math.sin(self.yaw_rad) * dt
        # Protocol 4.2 reports integrated yaw; keep it continuous.  The ROS
        # quaternion publisher may normalize only when converting orientation.
        self.yaw_rad += wz * dt

        if self.args.ticks_per_meter > 0.0:
            half_track = self.args.wheel_separation_m * 0.5
            left_m_s = vx - wz * half_track
            right_m_s = vx + wz * half_track
            self.left_ticks_float += left_m_s * dt * self.args.ticks_per_meter
            self.right_ticks_float += right_m_s * dt * self.args.ticks_per_meter

    def check_command_watchdog(self, now: float) -> None:
        if self.session_id == 0 or self.command_deadline is None:
            return
        if now > self.command_deadline and not self.watchdog_active:
            self.watchdog_active = True
            self.runtime.watchdog_trips += 1
            self._zero_velocity()
            self.control_mode = MODE_QUICK_STOP
            self.safety_state = SAFETY_CMD_TIMEOUT_STOP
            self.status_flags |= STATUS_CMD_TIMEOUT | STATUS_BRAKE_ACTIVE
            LOGGER.warning(
                "CMD lease expired after valid_ms=%d: QUICK_STOP, velocity=0",
                self.last_valid_ms,
            )
        if (
            self.last_valid_cmd_time is not None
            and now - self.last_valid_cmd_time > 0.5
            and not self.hard_timeout_active
        ):
            self.hard_timeout_active = True
            self.runtime.hard_timeout_trips += 1
            self._zero_velocity()
            self.control_mode = MODE_QUICK_STOP
            self.safety_state = SAFETY_CMD_TIMEOUT_STOP
            self.status_flags |= (
                STATUS_CMD_TIMEOUT
                | STATUS_COMM_HARD_TIMEOUT
                | STATUS_BRAKE_ACTIVE
            )
            LOGGER.warning(
                "Communication hard timeout after 500 ms: locked until STOP"
            )

    def handle_frame(self, frame: Frame, now: float) -> None:
        if frame.message_type in (
            TYPE_SET_PARAM,
            TYPE_GET_PARAM,
            TYPE_CLEAR_FAULT,
        ):
            self._handle_maintenance(frame, now)
            return
        if frame.message_type != TYPE_CMD_VEL:
            self.runtime.unknown_type_frames += 1
            self.warnings.warning(
                "unknown_type",
                now,
                "Ignoring unsupported/unknown host frame type=0x%02X seq=%d",
                frame.message_type,
                frame.sequence,
            )
            return
        if len(frame.payload) != struct.calcsize(CMD_FORMAT):
            self.runtime.command_payload_errors += 1
            self.warnings.warning(
                "cmd_length",
                now,
                "Rejecting CMD seq=%d with payload length=%d (expected 10)",
                frame.sequence,
                len(frame.payload),
            )
            return

        session_id, vx_mm_s, wz_mrad_s, valid_ms, mode, flags = struct.unpack(
            CMD_FORMAT, frame.payload
        )
        if (
            session_id == 0
            or not 50 <= valid_ms <= 300
            or mode > MODE_DISABLE
            or flags & ~ALLOWED_COMMAND_FLAGS
            or not flags & FLAG_COMMAND_VALID
        ):
            self.runtime.command_payload_errors += 1
            self.warnings.warning(
                "cmd_fields",
                now,
                "Rejecting invalid CMD seq=%d session=%d valid_ms=%d mode=%d flags=0x%02X",
                frame.sequence,
                session_id,
                valid_ms,
                mode,
                flags,
            )
            return

        if self.session_id == 0:
            if session_id in self.retired_sessions:
                self.runtime.session_errors += 1
                self.warnings.warning(
                    "retired_session",
                    now,
                    "Rejecting retired CMD session=%d",
                    session_id,
                )
                return
            self._adopt_session(session_id, now, "initial")
        elif session_id != self.session_id:
            if session_id in self.retired_sessions:
                self.runtime.session_errors += 1
                self.warnings.warning(
                    "retired_session",
                    now,
                    "Rejecting retired CMD session=%d",
                    session_id,
                )
                return
            if self.session_expired(now):
                self._adopt_session(session_id, now, "expired-session replacement")
            else:
                self.runtime.session_errors += 1
                self.warnings.warning(
                    "session_mismatch",
                    now,
                    "Rejecting CMD session=%d while active session=%d",
                    session_id,
                    self.session_id,
                )
                return

        if self.hard_timeout_active and mode != MODE_STOP:
            self.runtime.hard_timeout_rejections += 1
            self.warnings.warning(
                "hard_timeout_mode",
                now,
                "Rejecting mode=%s while hard-timeout lock requires STOP",
                mode_name(mode),
            )
            return
        if not self.session_stop_established and mode != MODE_STOP:
            self.runtime.session_errors += 1
            self.warnings.warning(
                "session_requires_stop",
                now,
                "Rejecting mode=%s before session STOP is established",
                mode_name(mode),
            )
            return

        if not self.command_sequences.accept(frame.sequence):
            return

        previous_mode = self.control_mode
        self.runtime.valid_cmd_frames += 1
        self.cmd_seq_echo = frame.sequence
        self.last_valid_cmd_time = now
        self.last_valid_ms = valid_ms
        self.command_deadline = now + valid_ms / 1000.0
        self.watchdog_active = False
        self.status_flags &= ~STATUS_CMD_TIMEOUT
        if self.hard_timeout_active and mode == MODE_STOP:
            self.hard_timeout_active = False
            self.status_flags &= ~STATUS_COMM_HARD_TIMEOUT
        if mode == MODE_STOP:
            self.session_stop_established = True

        self.command_vx_m_s = vx_mm_s / 1000.0
        self.command_wz_rad_s = wz_mrad_s / 1000.0
        self.control_mode = mode

        if self.fault_active:
            self._force_fault_stop()
        elif mode == MODE_VELOCITY:
            self.applied_vx_m_s = self.command_vx_m_s
            self.applied_wz_rad_s = self.command_wz_rad_s
            self.actual_vx_m_s = self.applied_vx_m_s
            self.actual_wz_rad_s = self.applied_wz_rad_s
            self.safety_state = SAFETY_NORMAL
            self.status_flags |= STATUS_MOTOR_ENABLED
            self.status_flags &= ~STATUS_BRAKE_ACTIVE
        elif mode == MODE_DISABLE:
            self._zero_velocity()
            self.safety_state = SAFETY_DISABLED
            self.status_flags &= ~STATUS_MOTOR_ENABLED
            self.status_flags |= STATUS_BRAKE_ACTIVE
        else:
            self._zero_velocity()
            self.safety_state = SAFETY_NORMAL
            self.status_flags |= STATUS_MOTOR_ENABLED
            if flags & FLAG_ACTIVE_BRAKE_REQUEST or mode == MODE_QUICK_STOP:
                self.status_flags |= STATUS_BRAKE_ACTIVE
            else:
                self.status_flags &= ~STATUS_BRAKE_ACTIVE

        if previous_mode != self.control_mode:
            LOGGER.info(
                "CMD mode %s -> %s seq=%d vx=%.3f m/s wz=%.3f rad/s valid=%d ms",
                mode_name(previous_mode),
                mode_name(self.control_mode),
                frame.sequence,
                self.command_vx_m_s,
                self.command_wz_rad_s,
                valid_ms,
            )

        # Apply the already-latched Protocol 4.3 direction gate to every new
        # command. Trigger/release counters advance only on ultrasonic sample
        # ticks, matching the formal consecutive-frame rule.
        self._apply_protocol43_direction_gate(now)
        self._apply_protocol44_gate(now)

    def _adopt_session(self, session_id: int, now: float, reason: str) -> None:
        old_session = self.session_id
        if old_session != 0:
            self.retired_sessions.add(old_session)
        self.session_id = session_id
        self.session_stop_established = False
        self.runtime.session_adoptions += 1
        self.command_sequences.reset()
        for tracker in self.maintenance_sequences.values():
            tracker.reset()
        self.maintenance_cache.clear()
        self.command_deadline = None
        self.last_valid_cmd_time = None
        self.watchdog_active = False
        self.hard_timeout_active = False
        self.status_flags &= ~STATUS_COMM_HARD_TIMEOUT
        self.protocol44_rearm_required = False
        self._zero_velocity()
        LOGGER.info(
            "Session adopted: old=%d new=%d reason=%s at=%.3f",
            old_session,
            session_id,
            reason,
            now,
        )

    def _zero_velocity(self) -> None:
        self.applied_vx_m_s = 0.0
        self.applied_wz_rad_s = 0.0
        self.actual_vx_m_s = 0.0
        self.actual_wz_rad_s = 0.0

    def _force_fault_stop(self) -> None:
        self._zero_velocity()
        self.control_mode = MODE_QUICK_STOP
        self.safety_state = SAFETY_FAULT_STOP
        self.status_flags |= STATUS_BRAKE_ACTIVE

    def inject_fault(self, fault_name: str) -> None:
        if self.fault_active:
            return
        self.fault_active = True
        self.fault_condition_active = True
        self.status_flags |= FAULT_BITS[fault_name]
        self._force_fault_stop()
        LOGGER.error(
            "Injected defined Protocol 4 status fault: %s (bit=0x%08X)",
            fault_name,
            FAULT_BITS[fault_name],
        )

    def recover_fault_condition(self) -> None:
        if not self.fault_condition_active:
            return
        self.fault_condition_active = False
        LOGGER.warning(
            "Injected fault condition recovered; latch awaits CLEAR_FAULT"
        )

    def reboot(self, now: float) -> None:
        old_boot_id = self.boot_id
        self.boot_id = (self.boot_id + 1) & 0xFFFF
        if self.boot_id == 0:
            self.boot_id = 1

        self.runtime.simulated_reboots += 1
        if self.session_id != 0:
            self.retired_sessions.add(self.session_id)
        self.session_id = 0
        self.session_stop_established = False
        self.cmd_seq_echo = 0
        self.command_sequences.reset()
        for tracker in self.maintenance_sequences.values():
            tracker.reset()
        self.maintenance_cache.clear()
        self.last_valid_cmd_time = None
        self.command_deadline = None
        self.last_valid_ms = 0
        self.watchdog_active = False
        self.hard_timeout_active = False
        self.command_vx_m_s = 0.0
        self.command_wz_rad_s = 0.0
        self._zero_velocity()
        self.control_mode = MODE_STOP
        self.safety_state = SAFETY_NORMAL
        self.status_flags = STATUS_MOTOR_ENABLED | STATUS_BRAKE_ACTIVE
        if self.args.protocol41_basic_odom_invalid:
            self.status_flags |= STATUS_ODOM_INVALID
        self.fault_active = False
        self.fault_condition_active = False
        self._load_flash_after_reboot()
        self.ultrasonic_active_mask = 0
        self.ultrasonic_stop_mask = 0
        self.ultrasonic_fault_mask = 0
        self.ultrasonic_trigger_counts = [0] * 4
        self.ultrasonic_release_counts = [0] * 4
        self.protocol43_physical_phase = None
        self.protocol43_physical_frame = 0
        self.protocol44_rearm_required = False
        self.restart_flag_until = now + 1.0
        self.boot_time = now
        self.last_integration_time = now
        if self.args.reset_odometry_on_reboot:
            self.x_m = 0.0
            self.y_m = 0.0
            self.yaw_rad = 0.0
            self.left_ticks_float = 0.0
            self.right_ticks_float = 0.0
        LOGGER.warning(
            "Simulated lower reboot: boot_id %d -> %d, session cleared, odometry_%s",
            old_boot_id,
            self.boot_id,
            "reset" if self.args.reset_odometry_on_reboot else "preserved",
        )

    def _next_maintenance_response_sequence(self, message_type: int) -> int:
        sequence = self.maintenance_response_sequences[message_type]
        self.maintenance_response_sequences[message_type] = (
            sequence + 1
        ) & 0xFFFF
        return sequence

    def _maintenance_response(
        self,
        response_type: int,
        transaction_id: int,
        request_type: int,
        result_code: int,
        error_code: int,
    ) -> bytes:
        payload = struct.pack(
            MAINTENANCE_RESPONSE_FORMAT,
            transaction_id,
            request_type,
            result_code,
            error_code,
            self.parameter_version,
        )
        return encode_frame(
            response_type,
            self._next_maintenance_response_sequence(response_type),
            payload,
        )

    def _param_report(self, transaction_id: int, param_id: int) -> bytes:
        payload = struct.pack(
            PARAM_REPORT_FORMAT,
            transaction_id,
            param_id,
            1,
            self.parameter_sources[param_id],
            int(
                self.parameters[param_id]
                == self.persisted_parameters[param_id]
            ),
            0,
            self.parameters[param_id],
            self.parameter_version,
        )
        return encode_frame(
            TYPE_PARAM_REPORT,
            self._next_maintenance_response_sequence(TYPE_PARAM_REPORT),
            payload,
        )

    def _maintenance_nack(
        self,
        transaction_id: int,
        request_type: int,
        error_code: int,
        result_code: int = RESULT_REJECTED,
    ) -> List[bytes]:
        return [
            self._maintenance_response(
                TYPE_NACK,
                transaction_id,
                request_type,
                result_code,
                error_code,
            )
        ]

    def _queue_maintenance_responses(self, responses: List[bytes]) -> None:
        fault = self.args.maintenance_fault
        if not self.maintenance_fault_consumed and fault == "drop_first":
            self.maintenance_fault_consumed = True
            self.runtime.maintenance_response_drops += len(responses)
            return
        self.pending_responses.extend(responses)
        if not self.maintenance_fault_consumed and fault == "duplicate_first":
            self.maintenance_fault_consumed = True
            self.runtime.maintenance_response_duplicates += len(responses)
            self.pending_responses.extend(responses)

    def _handle_maintenance(self, frame: Frame, _now: float) -> None:
        self.runtime.maintenance_requests += 1
        expected_lengths = {
            TYPE_SET_PARAM: struct.calcsize(SET_PARAM_FORMAT),
            TYPE_GET_PARAM: struct.calcsize(GET_PARAM_FORMAT),
            TYPE_CLEAR_FAULT: struct.calcsize(CLEAR_FAULT_FORMAT),
        }
        transaction_id = frame.sequence
        if frame.message_type != TYPE_CLEAR_FAULT and len(frame.payload) >= 2:
            transaction_id = struct.unpack_from("<H", frame.payload)[0]
        cache_key = (self.session_id, transaction_id)
        cached = self.maintenance_cache.get(cache_key)
        if cached is not None:
            cached_type, cached_payload, cached_responses = cached
            if (
                cached_type == frame.message_type
                and cached_payload == frame.payload
            ):
                self.runtime.maintenance_replays += 1
                self._queue_maintenance_responses(cached_responses)
                return
            responses = self._maintenance_nack(
                transaction_id,
                frame.message_type,
                ERROR_DUPLICATE_TRANSACTION_CONFLICT,
            )
            self._queue_maintenance_responses(responses)
            return

        if (
            transaction_id == 0
            or (
                frame.message_type != TYPE_CLEAR_FAULT
                and transaction_id != frame.sequence
            )
            or len(frame.payload) != expected_lengths[frame.message_type]
        ):
            responses = self._maintenance_nack(
                max(1, transaction_id), frame.message_type, ERROR_MALFORMED
            )
        elif self.session_id == 0:
            responses = self._maintenance_nack(
                transaction_id, frame.message_type, ERROR_SESSION_NOT_READY
            )
        elif not self.maintenance_sequences[frame.message_type].accept(
            frame.sequence
        ):
            # A byte-identical retry was handled by the transaction cache
            # above. An uncached duplicate/old sequence must not execute.
            return
        elif (
            abs(self.actual_vx_m_s) > 1.0e-6
            or abs(self.actual_wz_rad_s) > 1.0e-6
            or (
                frame.message_type == TYPE_SET_PARAM
                and self.control_mode not in (MODE_STOP, MODE_DISABLE)
            )
            or (
                frame.message_type != TYPE_SET_PARAM
                and self.control_mode
                not in (MODE_STOP, MODE_QUICK_STOP, MODE_DISABLE)
            )
        ):
            responses = self._maintenance_nack(
                transaction_id, frame.message_type, ERROR_ROBOT_NOT_STOPPED
            )
        elif (
            self.args.maintenance_fault == "nack_first"
            and not self.maintenance_fault_consumed
        ):
            self.maintenance_fault_consumed = True
            self.runtime.maintenance_forced_nacks += 1
            responses = self._maintenance_nack(
                transaction_id, frame.message_type, ERROR_INTERNAL
            )
        else:
            responses = self._execute_maintenance(frame, transaction_id, _now)

        self.maintenance_cache[cache_key] = (
            frame.message_type,
            frame.payload,
            list(responses),
        )
        self._queue_maintenance_responses(responses)

    def _execute_maintenance(
        self, frame: Frame, transaction_id: int, now: float
    ) -> List[bytes]:
        if frame.message_type == TYPE_GET_PARAM:
            _, param_id = struct.unpack(GET_PARAM_FORMAT, frame.payload)
            if param_id not in self.parameters:
                return self._maintenance_nack(
                    transaction_id, frame.message_type, ERROR_PARAM_NOT_FOUND
                )
            return [
                self._maintenance_response(
                    TYPE_ACK,
                    transaction_id,
                    frame.message_type,
                    RESULT_SUCCESS,
                    ERROR_NONE,
                ),
                self._param_report(transaction_id, param_id),
            ]

        if frame.message_type == TYPE_SET_PARAM:
            _, param_id, value_type, persist, value_bits = struct.unpack(
                SET_PARAM_FORMAT, frame.payload
            )
            if param_id not in self.parameters:
                return self._maintenance_nack(
                    transaction_id, frame.message_type, ERROR_PARAM_NOT_FOUND
                )
            if value_type != 1:
                return self._maintenance_nack(
                    transaction_id,
                    frame.message_type,
                    ERROR_VALUE_TYPE_MISMATCH,
                )
            if persist not in (0, 1):
                return self._maintenance_nack(
                    transaction_id,
                    frame.message_type,
                    ERROR_INVALID_PERSIST_FLAG,
                )
            if self.fault_active:
                return self._maintenance_nack(
                    transaction_id,
                    frame.message_type,
                    ERROR_FAULT_CONDITION_ACTIVE,
                )
            minimum, maximum = PARAMETER_RANGES[param_id]
            if not minimum <= value_bits <= maximum:
                return self._maintenance_nack(
                    transaction_id,
                    frame.message_type,
                    ERROR_VALUE_OUT_OF_RANGE,
                )
            changed = self.parameters[param_id] != value_bits
            new_version = self.parameter_version
            if changed:
                new_version = (new_version + 1) & 0xFFFFFFFF
                if new_version == 0:
                    new_version = 1
            proposed = dict(self.parameters)
            proposed[param_id] = value_bits
            persistence_changed = self.persisted_parameters != proposed
            if persist and persistence_changed and not self.maintenance_fault_consumed:
                if self.args.maintenance_fault == "flash_failure":
                    self.maintenance_fault_consumed = True
                    self.runtime.flash_failures += 1
                    return self._maintenance_nack(
                        transaction_id,
                        frame.message_type,
                        ERROR_FLASH_WRITE_FAILED,
                        RESULT_FAILED_NO_CHANGE,
                    )
                if self.args.maintenance_fault == "power_loss":
                    self.maintenance_fault_consumed = True
                    self.runtime.simulated_power_losses += 1
                    self._stage_flash_bank(
                        proposed, new_version, committed=False
                    )
                    self.scheduled_reboot_at = now
                    return []
            if persist and persistence_changed:
                self._stage_flash_bank(
                    proposed, new_version, committed=True
                )
            self.parameters[param_id] = value_bits
            self.parameter_sources[param_id] = 2
            self.parameter_version = new_version
            if persist and self.args.reboot_after_persist_delay is not None:
                self.scheduled_reboot_at = (
                    now + self.args.reboot_after_persist_delay
                )
            return [
                self._maintenance_response(
                    TYPE_ACK,
                    transaction_id,
                    frame.message_type,
                    RESULT_SUCCESS,
                    ERROR_NONE,
                )
            ]

        fault_mask, confirm_code = struct.unpack(
            CLEAR_FAULT_FORMAT, frame.payload
        )
        if confirm_code != 0xA55A:
            return self._maintenance_nack(
                transaction_id, frame.message_type, ERROR_CONFIRM_CODE_MISMATCH
            )
        if fault_mask == 0 or fault_mask & ~CLEARABLE_FAULT_MASK:
            return self._maintenance_nack(
                transaction_id,
                frame.message_type,
                ERROR_FAULT_CONDITION_ACTIVE,
            )
        if (
            self.fault_condition_active
            or fault_mask & self.status_flags != fault_mask
        ):
            return self._maintenance_nack(
                transaction_id,
                frame.message_type,
                ERROR_FAULT_CONDITION_ACTIVE,
            )
        self.status_flags &= ~fault_mask
        self.fault_active = False
        self.safety_state = SAFETY_NORMAL
        self.control_mode = MODE_STOP
        return [
            self._maintenance_response(
                TYPE_ACK,
                transaction_id,
                frame.message_type,
                RESULT_SUCCESS,
                ERROR_NONE,
            )
        ]

    def base_state_payload(self, now: float) -> bytes:
        status_flags = self.status_flags
        if now < self.restart_flag_until:
            status_flags |= STATUS_LOWER_RESTARTED
        else:
            status_flags &= ~STATUS_LOWER_RESTARTED

        half_track = self.args.wheel_separation_m * 0.5
        left_m_s = self.actual_vx_m_s - self.actual_wz_rad_s * half_track
        right_m_s = self.actual_vx_m_s + self.actual_wz_rad_s * half_track
        return struct.pack(
            BASE_STATE_FORMAT,
            self.boot_id,
            self.session_id,
            self.cmd_seq_echo,
            self.lower_stamp_ms(now),
            self.command_age_ms(now),
            clamp_i32(round(self.x_m * 1000.0)),
            clamp_i32(round(self.y_m * 1000.0)),
            clamp_i32(round(self.yaw_rad * 1000.0)),
            clamp_i16(round(self.command_vx_m_s * 1000.0)),
            clamp_i16(round(self.command_wz_rad_s * 1000.0)),
            clamp_i16(round(self.applied_vx_m_s * 1000.0)),
            clamp_i16(round(self.applied_wz_rad_s * 1000.0)),
            clamp_i16(round(self.actual_vx_m_s * 1000.0)),
            clamp_i16(round(self.actual_wz_rad_s * 1000.0)),
            clamp_i16(round(left_m_s * 1000.0)),
            clamp_i16(round(right_m_s * 1000.0)),
            clamp_i64(round(self.left_ticks_float)),
            clamp_i64(round(self.right_ticks_float)),
            self.control_mode,
            self.safety_state,
            status_flags,
            self.args.battery_mv,
        )

    def _protocol43_scenario(self, now: float) -> str:
        scenario = self.args.protocol43_scenario
        if now - self.boot_time < self.args.protocol43_scenario_after:
            scenario = "normal"
        if (
            self.args.protocol43_recover_after is not None
            and now - self.boot_time >= self.args.protocol43_recover_after
        ):
            if scenario == "release_invalid":
                scenario = "release_invalid_recovery"
            else:
                scenario = "normal"
        return scenario

    def _protocol43_phase_frame(self, phase: str) -> int:
        if phase != self.protocol43_physical_phase:
            self.protocol43_physical_phase = phase
            self.protocol43_physical_frame = 0
        frame = self.protocol43_physical_frame
        self.protocol43_physical_frame += 1
        return frame

    def _protocol43_physical_state(
        self, now: float
    ) -> Tuple[List[int], int]:
        scenario = self._protocol43_scenario(now)
        scenario_frame = self._protocol43_phase_frame(scenario)
        distances = list(self.ultrasonic_mm[:4])
        valid_mask = 0x0F
        obstacle_masks = {
            "front_obstacle": 0x03,
            "rear_obstacle": 0x0C,
            "left_obstacle": 0x01,
            "right_obstacle": 0x08,
        }
        if scenario in obstacle_masks:
            for index in range(4):
                if obstacle_masks[scenario] & (1 << index):
                    distances[index] = self.args.ultrasonic_stop_distance_mm
        elif scenario == "release_invalid":
            distances[0] = self.args.ultrasonic_stop_distance_mm
        elif scenario == "release_invalid_recovery":
            distances[0] = self.args.ultrasonic_release_distance_mm + 1
            if scenario_frame == 2:
                valid_mask &= ~0x01
                distances[0] = 0xFFFF
        elif scenario == "threshold_jitter":
            jitter = (
                self.args.ultrasonic_stop_distance_mm,
                self.args.ultrasonic_stop_distance_mm + 1,
                self.args.ultrasonic_stop_distance_mm,
                self.args.ultrasonic_stop_distance_mm,
            )
            distances[0] = jitter[min(scenario_frame, len(jitter) - 1)]
        elif scenario in ("single_fault", "multi_fault"):
            fault_bits = 0x01 if scenario == "single_fault" else 0x09
            valid_mask &= ~fault_bits
            for index in range(4):
                if fault_bits & (1 << index):
                    distances[index] = 0xFFFF
        elif scenario == "rear_fault":
            valid_mask &= ~0x04
            distances[2] = 0xFFFF
        elif scenario == "illegal_distance":
            valid_mask &= ~0x01
            distances[0] = 0
        return distances, valid_mask

    def _desired_ultrasonic_active_mask(self) -> int:
        if abs(self.command_wz_rad_s) > 1.0e-9:
            return 0x0F
        if self.command_vx_m_s > 1.0e-9:
            return 0x03
        if self.command_vx_m_s < -1.0e-9:
            return 0x0C
        return 0

    def _update_protocol43_latches(self, now: float) -> Tuple[List[int], int]:
        distances, valid_mask = self._protocol43_physical_state(now)
        active_mask = self._desired_ultrasonic_active_mask()
        for index in range(4):
            bit = 1 << index
            valid = bool(valid_mask & bit) and distances[index] != 0xFFFF
            triggered = bool(
                active_mask & bit
                and valid
                and distances[index] <= self.args.ultrasonic_stop_distance_mm
            )
            if triggered:
                self.ultrasonic_trigger_counts[index] += 1
                self.ultrasonic_release_counts[index] = 0
                if (
                    self.ultrasonic_trigger_counts[index]
                    >= self.args.ultrasonic_trigger_count
                ):
                    self.ultrasonic_stop_mask |= bit
            else:
                self.ultrasonic_trigger_counts[index] = 0
                if self.ultrasonic_stop_mask & bit:
                    if (
                        valid
                        and distances[index]
                        > self.args.ultrasonic_release_distance_mm
                    ):
                        self.ultrasonic_release_counts[index] += 1
                        if (
                            self.ultrasonic_release_counts[index]
                            >= self.args.ultrasonic_release_count
                        ):
                            self.ultrasonic_stop_mask &= ~bit
                            self.ultrasonic_release_counts[index] = 0
                    else:
                        self.ultrasonic_release_counts[index] = 0
        self.ultrasonic_active_mask = active_mask
        self.ultrasonic_fault_mask = (~valid_mask) & 0x0F
        if self.ultrasonic_stop_mask:
            self.status_flags |= STATUS_ULTRASONIC_STOP
        else:
            self.status_flags &= ~STATUS_ULTRASONIC_STOP
        if self.ultrasonic_fault_mask:
            self.status_flags |= STATUS_ULTRASONIC_FAULT
        else:
            self.status_flags &= ~STATUS_ULTRASONIC_FAULT
        self._apply_protocol43_direction_gate(now)
        return distances, valid_mask

    def _apply_protocol43_direction_gate(self, _now: float) -> None:
        active_mask = self._desired_ultrasonic_active_mask()
        self.ultrasonic_active_mask = active_mask
        direction_blocked = bool(
            active_mask
            & (self.ultrasonic_stop_mask | self.ultrasonic_fault_mask)
        )
        if self.control_mode == MODE_VELOCITY and direction_blocked:
            self._zero_velocity()
            self.control_mode = MODE_QUICK_STOP
            self.safety_state = SAFETY_OBSTACLE_STOP
            self.status_flags |= STATUS_BRAKE_ACTIVE
        elif self.control_mode == MODE_VELOCITY:
            self.safety_state = SAFETY_NORMAL
            self.status_flags &= ~STATUS_BRAKE_ACTIVE

    def _protocol44_scenario(self, now: float) -> str:
        scenario = getattr(self.args, "protocol44_scenario", "normal")
        elapsed = now - self.boot_time
        scenario_after = getattr(self.args, "protocol44_scenario_after", 0.0)
        recover_after = getattr(self.args, "protocol44_recover_after", None)
        if elapsed < scenario_after:
            return "normal"
        if (
            recover_after is not None
            and elapsed >= recover_after
        ):
            return "normal"
        if scenario == "recovery_jitter":
            phase = int(max(0.0, elapsed) * self.args.ultrasonic_rate)
            return "hard_stop" if phase % 2 == 0 else "normal"
        return scenario

    def _apply_protocol44_gate(self, now: float) -> None:
        scenario = self._protocol44_scenario(now)
        protective = scenario in ("stop", "hard_stop", "active_fault")
        if protective:
            self.protocol44_rearm_required = True
            self._zero_velocity()
            self.control_mode = MODE_QUICK_STOP
            self.safety_state = (
                SAFETY_FAULT_STOP
                if scenario == "active_fault"
                else SAFETY_OBSTACLE_STOP
            )
            self.status_flags |= STATUS_BRAKE_ACTIVE
            return
        if getattr(self, "protocol44_rearm_required", False):
            self._zero_velocity()
            if self.control_mode == MODE_STOP:
                self.protocol44_rearm_required = False
            else:
                self.control_mode = MODE_QUICK_STOP
                self.status_flags |= STATUS_BRAKE_ACTIVE
            return
        if scenario == "warning" and self.control_mode == MODE_VELOCITY:
            forward_limit = getattr(
                self.args, "protocol44_warning_forward_limit_mm_s", 300
            ) / 1000.0
            reverse_limit = getattr(
                self.args, "protocol44_warning_reverse_limit_mm_s", 250
            ) / 1000.0
            rotation_limit = getattr(
                self.args, "protocol44_warning_rotation_limit_mrad_s", 200
            ) / 1000.0
            self.applied_vx_m_s = max(
                -reverse_limit, min(forward_limit, self.command_vx_m_s)
            )
            self.applied_wz_rad_s = max(
                -rotation_limit, min(rotation_limit, self.command_wz_rad_s)
            )
            self.actual_vx_m_s = self.applied_vx_m_s
            self.actual_wz_rad_s = self.applied_wz_rad_s
            self.safety_state = SAFETY_SPEED_LIMITED

    def _protocol44_ultrasonic_fields(
        self,
        now: float,
        distances: List[int],
        valid_mask: int,
        active_mask: int,
        stop_mask: int,
        safety_state: int,
        forward_limit: int,
        reverse_limit: int,
        rotation_limit: int,
    ) -> Tuple[List[int], int, int, int, int, int, int, int, int, int]:
        scenario = self._protocol44_scenario(now)
        if scenario == "normal":
            if getattr(self, "protocol44_scenario_was_active", False):
                self.status_flags &= ~(
                    STATUS_ULTRASONIC_LIMITED
                    | STATUS_ULTRASONIC_STOP
                    | STATUS_ULTRASONIC_FAULT
                )
                if not self.watchdog_active and not self.fault_active:
                    self.safety_state = SAFETY_NORMAL
            self.protocol44_scenario_was_active = False
            self._apply_protocol44_gate(now)
            return (
                distances,
                valid_mask,
                active_mask,
                0,
                stop_mask,
                0,
                safety_state,
                forward_limit,
                reverse_limit,
                rotation_limit,
            )

        self.protocol44_scenario_was_active = True
        warning_mask = 0
        hard_stop_mask = 0
        active_mask = active_mask or 0x03
        self.status_flags &= ~(
            STATUS_ULTRASONIC_LIMITED
            | STATUS_ULTRASONIC_STOP
            | STATUS_ULTRASONIC_FAULT
        )
        if scenario == "warning":
            warning_mask = active_mask & -active_mask
            stop_mask = 0
            safety_state = SAFETY_SPEED_LIMITED
            forward_limit = getattr(
                self.args, "protocol44_warning_forward_limit_mm_s", 300
            )
            reverse_limit = getattr(
                self.args, "protocol44_warning_reverse_limit_mm_s", 250
            )
            rotation_limit = getattr(
                self.args, "protocol44_warning_rotation_limit_mrad_s", 200
            )
            self.status_flags |= STATUS_ULTRASONIC_LIMITED
            self.safety_state = SAFETY_SPEED_LIMITED
        elif scenario == "active_fault":
            active_mask |= 0x01
            valid_mask &= ~0x01
            distances[0] = 0xFFFF
            stop_mask = 0
            safety_state = SAFETY_FAULT_STOP
            forward_limit = reverse_limit = rotation_limit = 0
            self.status_flags |= STATUS_ULTRASONIC_FAULT
        else:
            stop_mask = 0x01 if scenario == "stop" else 0
            hard_stop_mask = 0x08 if scenario == "hard_stop" else 0
            safety_state = SAFETY_OBSTACLE_STOP
            forward_limit = reverse_limit = rotation_limit = 0
            self.status_flags |= STATUS_ULTRASONIC_STOP
        self._apply_protocol44_gate(now)
        return (
            distances,
            valid_mask,
            active_mask,
            warning_mask,
            stop_mask,
            hard_stop_mask,
            safety_state,
            forward_limit,
            reverse_limit,
            rotation_limit,
        )

    def ultrasonic_state_payload(self, now: float) -> bytes:
        scenario = self._protocol43_scenario(now)
        distances, valid_mask = self._update_protocol43_latches(now)
        active_mask = self.ultrasonic_active_mask
        stop_mask = self.ultrasonic_stop_mask
        safety_state = SAFETY_NORMAL
        forward_limit = self.args.forward_limit_mm_s
        reverse_limit = self.args.reverse_limit_mm_s
        rotation_limit = self.args.rotation_limit_mrad_s

        if stop_mask:
            safety_state = SAFETY_OBSTACLE_STOP
            forward_limit = reverse_limit = rotation_limit = 0

        if scenario in ("stop_metadata_mismatch", "stop_limit_mismatch"):
            distances[0] = min(distances[0], 80)
            stop_mask = 0x01
            if scenario == "stop_metadata_mismatch":
                safety_state = SAFETY_NORMAL
            else:
                safety_state = SAFETY_OBSTACLE_STOP
            forward_limit = self.args.forward_limit_mm_s
            reverse_limit = self.args.reverse_limit_mm_s
            rotation_limit = self.args.rotation_limit_mrad_s

        (
            distances,
            valid_mask,
            active_mask,
            warning_mask,
            stop_mask,
            hard_stop_mask,
            safety_state,
            forward_limit,
            reverse_limit,
            rotation_limit,
        ) = self._protocol44_ultrasonic_fields(
            now,
            distances,
            valid_mask,
            active_mask,
            stop_mask,
            safety_state,
            forward_limit,
            reverse_limit,
            rotation_limit,
        )
        fault_mask = (~valid_mask) & 0x0F
        return struct.pack(
            ULTRASONIC_STATE_FORMAT,
            self.lower_stamp_ms(now),
            *distances,
            valid_mask,
            active_mask,
            warning_mask,
            stop_mask,
            hard_stop_mask,
            fault_mask,
            safety_state,
            forward_limit,
            reverse_limit,
            rotation_limit,
        )

    def stats_line(self, parser: ParserStats) -> str:
        if self.last_valid_cmd_time is None:
            last_cmd = "never"
        else:
            last_cmd = (
                f"mono={self.last_valid_cmd_time:.3f},"
                f"age={self.command_age_ms(time.monotonic())}ms"
            )
        return (
            f"rx_total={parser.rx_total_frames} valid_frames={parser.valid_frames} "
            f"valid_cmd={self.runtime.valid_cmd_frames} crc_err={parser.crc_errors} "
            f"len_err={parser.length_errors} version_err={parser.version_errors} "
            f"unknown={self.runtime.unknown_type_frames} "
            f"session_err={self.runtime.session_errors} dup={self.sequence_stats.duplicates} "
            f"old={self.sequence_stats.old_frames} jumps={self.sequence_stats.forward_jumps} "
            f"watchdogs={self.runtime.watchdog_trips} "
            f"hard_timeouts={self.runtime.hard_timeout_trips} "
            f"boot_id={self.boot_id} "
            f"session_id={self.session_id} last_cmd={last_cmd} "
            f"mode={mode_name(self.control_mode)} safety={self.safety_state} "
            f"pose=({self.x_m:.3f},{self.y_m:.3f},{self.yaw_rad:.3f}) "
            f"velocity=({self.actual_vx_m_s:.3f},{self.actual_wz_rad_s:.3f}) "
            f"tx_base={self.runtime.base_state_sent} "
            f"drop_base={self.runtime.base_state_dropped} "
            f"tx_us={self.runtime.ultrasonic_state_sent}"
            f" maintenance_rx={self.runtime.maintenance_requests}"
            f" maintenance_tx={self.runtime.maintenance_responses}"
            f" maintenance_replays={self.runtime.maintenance_replays}"
        )

    def stats_snapshot(self, parser: ParserStats) -> Dict[str, object]:
        return {
            "schema": "washbot.protocol44.fake-mcu-stats.v1",
            "wire_version": VERSION,
            "runtime": dataclasses.asdict(self.runtime),
            "parser": dataclasses.asdict(parser),
            "sequence": dataclasses.asdict(self.sequence_stats),
            "state": {
                "boot_id": self.boot_id,
                "session_id": self.session_id,
                "retired_sessions": sorted(self.retired_sessions),
                "session_stop_established": self.session_stop_established,
                "watchdog_active": self.watchdog_active,
                "hard_timeout_active": self.hard_timeout_active,
                "control_mode": self.control_mode,
                "safety_state": self.safety_state,
                "status_flags": self.status_flags,
                "actual_vx_m_s": self.actual_vx_m_s,
                "actual_wz_rad_s": self.actual_wz_rad_s,
                "parameter_version": self.parameter_version,
            },
            "fault_model": {
                "protocol44_scenario": self.args.protocol44_scenario,
                "maintenance_fault": self.args.maintenance_fault,
            },
        }


class SerialTransport:
    stream = True

    def __init__(self, port: str, baudrate: int) -> None:
        self.description = f"serial:{port}@{baudrate}"
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        configure_serial(self.fd, baudrate)

    def receive(self, timeout: float) -> List[bytes]:
        readable, _, _ = select.select([self.fd], [], [], max(0.0, timeout))
        if not readable:
            return []
        chunks: List[bytes] = []
        while True:
            try:
                chunk = os.read(self.fd, 4096)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                raise
            if not chunk:
                break
            chunks.append(chunk)
            if len(chunk) < 4096:
                break
        return chunks

    def send(self, data: bytes) -> None:
        view = memoryview(data)
        deadline = time.monotonic() + 1.0
        while view:
            try:
                written = os.write(self.fd, view)
                view = view[written:]
            except OSError as exc:
                if exc.errno not in (errno.EAGAIN, errno.EWOULDBLOCK):
                    raise
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise TimeoutError("serial write timed out")
                select.select([], [self.fd], [], min(0.1, remaining))

    def close(self) -> None:
        os.close(self.fd)


class UdpTransport:
    stream = False

    def __init__(
        self,
        listen_ip: str,
        listen_port: int,
        host_ip: str,
        host_port: int,
        runtime: RuntimeStats,
    ) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((listen_ip, listen_port))
        self.sock.setblocking(False)
        self.host = (socket.gethostbyname(host_ip), host_port)
        self.runtime = runtime
        self.description = (
            f"udp:{listen_ip}:{listen_port}->host:{self.host[0]}:{self.host[1]}"
        )

    def receive(self, timeout: float) -> List[bytes]:
        readable, _, _ = select.select([self.sock], [], [], max(0.0, timeout))
        if not readable:
            return []
        datagrams: List[bytes] = []
        while True:
            try:
                data, address = self.sock.recvfrom(65535)
            except BlockingIOError:
                break
            if address[0] != self.host[0] or address[1] != self.host[1]:
                self.runtime.unexpected_udp_peer += 1
                LOGGER.warning(
                    "Ignoring UDP datagram from unexpected peer %s:%d",
                    address[0],
                    address[1],
                )
                continue
            datagrams.append(data)
        return datagrams

    def send(self, data: bytes) -> None:
        sent = self.sock.sendto(data, self.host)
        if sent != len(data):
            raise OSError(f"short UDP send: {sent}/{len(data)}")

    def close(self) -> None:
        self.sock.close()


def configure_serial(fd: int, baudrate: int) -> None:
    speeds = {
        9600: termios.B9600,
        19200: termios.B19200,
        38400: termios.B38400,
        57600: termios.B57600,
        115200: termios.B115200,
        230400: termios.B230400,
    }
    if baudrate not in speeds:
        raise ValueError(f"unsupported baud rate: {baudrate}")
    attributes = termios.tcgetattr(fd)
    attributes[0] = 0
    attributes[1] = 0
    attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attributes[3] = 0
    attributes[4] = speeds[baudrate]
    attributes[5] = speeds[baudrate]
    attributes[6][termios.VMIN] = 0
    attributes[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attributes)
    termios.tcflush(fd, termios.TCIOFLUSH)


def clamp_i16(value: int) -> int:
    return max(-32768, min(32767, int(value)))


def clamp_i32(value: int) -> int:
    return max(-2147483648, min(2147483647, int(value)))


def clamp_i64(value: int) -> int:
    return max(-9223372036854775808, min(9223372036854775807, int(value)))


def mode_name(mode: int) -> str:
    return {
        MODE_STOP: "STOP",
        MODE_VELOCITY: "VELOCITY",
        MODE_QUICK_STOP: "QUICK_STOP",
        MODE_DISABLE: "DISABLE",
    }.get(mode, f"UNKNOWN({mode})")


def parse_us_distance(value: str) -> Tuple[int, float]:
    try:
        index_text, distance_text = value.split("=", 1)
        index = int(index_text)
        distance_m = float(distance_text)
    except (ValueError, TypeError) as exc:
        raise argparse.ArgumentTypeError("expected INDEX=DISTANCE_M") from exc
    if not 0 <= index <= 3:
        raise argparse.ArgumentTypeError("ultrasonic index must be in [0, 3]")
    if not math.isfinite(distance_m) or not 0.0 <= distance_m <= 65.534:
        raise argparse.ArgumentTypeError("distance must be in [0, 65.534] metres")
    return index, distance_m


def positive_rate(value: str) -> float:
    parsed = float(value)
    if not math.isfinite(parsed) or parsed <= 0.0:
        raise argparse.ArgumentTypeError("rate must be positive")
    return parsed


def non_negative_float(value: str) -> float:
    parsed = float(value)
    if not math.isfinite(parsed) or parsed < 0.0:
        raise argparse.ArgumentTypeError("value must be non-negative")
    return parsed


def non_negative_int(value: str) -> int:
    parsed = int(value)
    if parsed < 0:
        raise argparse.ArgumentTypeError("value must be non-negative")
    return parsed


def port_number(value: str) -> int:
    parsed = int(value)
    if not 1 <= parsed <= 65535:
        raise argparse.ArgumentTypeError("port must be in [1, 65535]")
    return parsed


def uint16_nonzero(value: str) -> int:
    parsed = int(value, 0)
    if not 1 <= parsed <= 0xFFFF:
        raise argparse.ArgumentTypeError("value must be a non-zero uint16")
    return parsed


def bounded_uint16(value: str) -> int:
    parsed = int(value, 0)
    if not 0 <= parsed <= 0xFFFF:
        raise argparse.ArgumentTypeError("value must fit uint16")
    return parsed


def build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Protocol 4 fake lower controller for washbot_base_driver"
    )
    parser.add_argument("--transport", choices=("serial", "udp"), required=True)
    parser.add_argument("--port", help="serial device/PTY path")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--listen-ip", default="127.0.0.1")
    parser.add_argument("--listen-port", type=port_number, default=20001)
    parser.add_argument("--host-ip", default="127.0.0.1")
    parser.add_argument("--host-port", type=port_number, default=20002)

    parser.add_argument("--base-state-rate", type=positive_rate, default=50.0)
    parser.add_argument("--ultrasonic-rate", type=positive_rate, default=20.0)
    parser.add_argument("--boot-id", type=uint16_nonzero, default=1)
    parser.add_argument("--battery-mv", type=bounded_uint16, default=24000)
    parser.add_argument("--wheel-separation-m", type=positive_rate, default=0.30)
    parser.add_argument(
        "--ticks-per-meter",
        type=non_negative_float,
        default=1000.0,
        help="simulator-only scale; Protocol 4 does not define this value",
    )
    parser.add_argument(
        "--reset-odometry-on-reboot",
        action="store_true",
        help="reset simulated pose/ticks when boot_id changes (default: preserve)",
    )
    parser.add_argument(
        "--protocol41-basic-odom-invalid",
        action="store_true",
        help=(
            "set non-fatal ODOM_INVALID and freeze pose/ticks while retaining "
            "command/applied/actual and wheel-velocity feedback"
        ),
    )

    parser.add_argument(
        "--ultrasonic-distance-m", type=non_negative_float, default=1.5
    )
    parser.add_argument(
        "--us-distance",
        action="append",
        type=parse_us_distance,
        default=[],
        metavar="INDEX=DISTANCE_M",
    )
    parser.add_argument("--forward-limit-mm-s", type=bounded_uint16, default=1000)
    parser.add_argument("--reverse-limit-mm-s", type=bounded_uint16, default=1000)
    parser.add_argument(
        "--rotation-limit-mrad-s", type=bounded_uint16, default=600
    )
    parser.add_argument(
        "--protocol43-scenario",
        choices=(
            "normal",
            "front_obstacle",
            "rear_obstacle",
            "left_obstacle",
            "right_obstacle",
            "single_fault",
            "multi_fault",
            "rear_fault",
            "release_invalid",
            "threshold_jitter",
            "illegal_distance",
            "stop_metadata_mismatch",
            "stop_limit_mismatch",
        ),
        default="normal",
        help="software-test scenario; not a statement of STM32 firmware behavior",
    )
    parser.add_argument(
        "--protocol43-scenario-after", type=non_negative_float, default=0.0
    )
    parser.add_argument("--protocol43-recover-after", type=non_negative_float)
    parser.add_argument(
        "--protocol44-scenario",
        choices=(
            "normal",
            "warning",
            "stop",
            "hard_stop",
            "active_fault",
            "recovery_jitter",
        ),
        default="normal",
        help="Protocol 4.4 software-contract injection; fake only",
    )
    parser.add_argument(
        "--protocol44-scenario-after", type=non_negative_float, default=0.0
    )
    parser.add_argument("--protocol44-recover-after", type=non_negative_float)
    parser.add_argument(
        "--protocol44-warning-forward-limit-mm-s",
        type=uint16_nonzero,
        default=300,
    )
    parser.add_argument(
        "--protocol44-warning-reverse-limit-mm-s",
        type=uint16_nonzero,
        default=250,
    )
    parser.add_argument(
        "--protocol44-warning-rotation-limit-mrad-s",
        type=uint16_nonzero,
        default=200,
    )
    parser.add_argument(
        "--ultrasonic-trigger-count", type=uint16_nonzero, default=2
    )
    parser.add_argument(
        "--ultrasonic-release-count", type=uint16_nonzero, default=5
    )
    parser.add_argument(
        "--ultrasonic-stop-distance-mm", type=bounded_uint16, default=300
    )
    parser.add_argument(
        "--ultrasonic-release-distance-mm", type=bounded_uint16, default=400
    )
    parser.add_argument("--drop-ultrasonic-after", type=non_negative_float)
    parser.add_argument(
        "--drop-ultrasonic-duration",
        type=non_negative_float,
        default=0.0,
        help="zero means never recover",
    )
    parser.add_argument(
        "--corrupt-ultrasonic-crc-every", type=non_negative_int, default=0
    )
    parser.add_argument(
        "--bad-ultrasonic-length-every", type=non_negative_int, default=0
    )

    parser.add_argument("--drop-base-state-after", type=non_negative_float)
    parser.add_argument(
        "--drop-base-state-duration",
        type=non_negative_float,
        default=0.0,
        help="zero means never recover",
    )
    parser.add_argument("--reboot-after", type=non_negative_float)
    parser.add_argument(
        "--reboot-after-persist-delay", type=non_negative_float
    )
    parser.add_argument("--fault-after", type=non_negative_float)
    parser.add_argument("--fault-recover-after", type=non_negative_float)
    parser.add_argument(
        "--fault-bit", choices=sorted(FAULT_BITS), default="left_driver_fault"
    )
    parser.add_argument(
        "--maintenance-fault",
        choices=(
            "none",
            "drop_first",
            "duplicate_first",
            "nack_first",
            "flash_failure",
            "power_loss",
        ),
        default="none",
        help="one-shot maintenance response/Flash fault injection",
    )
    parser.add_argument("--stats-interval", type=positive_rate, default=5.0)
    parser.add_argument("--run-for", type=non_negative_float)
    parser.add_argument(
        "--stats-json",
        type=pathlib.Path,
        help="write final machine-readable fake statistics",
    )
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING"), default="INFO")
    return parser


def validate_arguments(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    if args.transport == "serial" and not args.port:
        parser.error("--port is required for serial transport")
    if args.ultrasonic_distance_m > 65.534:
        parser.error("--ultrasonic-distance-m must be <= 65.534")
    if (
        args.ultrasonic_release_distance_mm
        <= args.ultrasonic_stop_distance_mm
    ):
        parser.error(
            "--ultrasonic-release-distance-mm must be greater than "
            "--ultrasonic-stop-distance-mm"
        )
    if (
        args.protocol44_recover_after is not None
        and args.protocol44_recover_after <= args.protocol44_scenario_after
    ):
        parser.error(
            "--protocol44-recover-after must be greater than "
            "--protocol44-scenario-after"
        )


def make_transport(args: argparse.Namespace, runtime: RuntimeStats):
    if args.transport == "serial":
        return SerialTransport(args.port, args.baudrate)
    return UdpTransport(
        args.listen_ip,
        args.listen_port,
        args.host_ip,
        args.host_port,
        runtime,
    )


def frames_from_input(
    chunks: Iterable[bytes],
    stream: bool,
    parser: StreamParser,
    parser_stats: ParserStats,
) -> Iterable[Frame]:
    for chunk in chunks:
        if stream:
            yield from parser.feed(chunk)
        else:
            frame = decode_datagram(chunk, parser_stats)
            if frame is not None:
                yield frame


def run(args: argparse.Namespace) -> int:
    parser_stats = ParserStats()
    stream_parser = StreamParser(parser_stats)
    simulator = FakeLowerController(args)
    transport = make_transport(args, simulator.runtime)
    running = True

    def request_stop(_signum: int, _frame: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    start = time.monotonic()
    base_period = 1.0 / args.base_state_rate
    ultrasonic_period = 1.0 / args.ultrasonic_rate
    next_base = start
    next_ultrasonic = start
    next_stats = start + args.stats_interval
    base_sequence = 0
    ultrasonic_sequence = 0
    drop_started = False
    drop_finished = False
    rebooted = False
    fault_injected = False
    fault_recovered = False

    LOGGER.info(
        "Starting Protocol 4 fake MCU: %s boot_id=%d BASE=%.1fHz ULTRASONIC=%.1fHz",
        transport.description,
        simulator.boot_id,
        args.base_state_rate,
        args.ultrasonic_rate,
    )
    LOGGER.info(
        "Policy: passive session echo; signed 4.4 maintenance ACK/NACK; "
        "valid_ms expiry -> QUICK_STOP + CMD_TIMEOUT + immediate zero"
    )

    try:
        while running:
            now = time.monotonic()
            elapsed = now - start
            if args.run_for is not None and elapsed >= args.run_for:
                break

            simulator.update_motion(now)
            simulator.check_command_watchdog(now)

            if (
                args.drop_base_state_after is not None
                and not drop_started
                and elapsed >= args.drop_base_state_after
            ):
                drop_started = True
                LOGGER.warning(
                    "BASE_STATE drop started at %.3fs duration=%s",
                    elapsed,
                    (
                        "infinite"
                        if args.drop_base_state_duration == 0.0
                        else f"{args.drop_base_state_duration:.3f}s"
                    ),
                )
            if (
                drop_started
                and not drop_finished
                and args.drop_base_state_duration > 0.0
                and elapsed
                >= args.drop_base_state_after + args.drop_base_state_duration
            ):
                drop_finished = True
                LOGGER.warning("BASE_STATE drop ended at %.3fs", elapsed)

            if (
                (
                    args.reboot_after is not None
                    and elapsed >= args.reboot_after
                )
                or (
                    simulator.scheduled_reboot_at is not None
                    and now >= simulator.scheduled_reboot_at
                )
            ) and not rebooted:
                rebooted = True
                simulator.reboot(now)
                simulator.scheduled_reboot_at = None
                base_sequence = 0
                ultrasonic_sequence = 0
                next_base = now
                next_ultrasonic = now

            if (
                args.fault_after is not None
                and not fault_injected
                and elapsed >= args.fault_after
            ):
                fault_injected = True
                simulator.inject_fault(args.fault_bit)
            if (
                args.fault_recover_after is not None
                and not fault_recovered
                and elapsed >= args.fault_recover_after
            ):
                fault_recovered = True
                simulator.recover_fault_condition()

            base_dropped = drop_started and not drop_finished
            if now >= next_base:
                skipped = max(1, int((now - next_base) / base_period) + 1)
                next_base += skipped * base_period
                if not base_dropped:
                    frame = encode_frame(
                        TYPE_BASE_STATE,
                        base_sequence,
                        simulator.base_state_payload(now),
                    )
                    try:
                        transport.send(frame)
                        simulator.runtime.base_state_sent += 1
                        base_sequence = (base_sequence + 1) & 0xFFFF
                    except OSError as exc:
                        simulator.runtime.tx_errors += 1
                        simulator.warnings.warning(
                            "base_tx", now, "BASE_STATE send failed: %s", exc
                        )
                else:
                    simulator.runtime.base_state_dropped += 1

            if now >= next_ultrasonic:
                skipped = max(1, int((now - next_ultrasonic) / ultrasonic_period) + 1)
                next_ultrasonic += skipped * ultrasonic_period
                ultrasonic_drop_active = (
                    args.drop_ultrasonic_after is not None
                    and elapsed >= args.drop_ultrasonic_after
                    and (
                        args.drop_ultrasonic_duration == 0.0
                        or elapsed
                        < args.drop_ultrasonic_after + args.drop_ultrasonic_duration
                    )
                )
                if ultrasonic_drop_active:
                    simulator.status_flags |= STATUS_ULTRASONIC_STALE
                else:
                    simulator.status_flags &= ~STATUS_ULTRASONIC_STALE
                if not ultrasonic_drop_active:
                    frame = bytearray(
                        encode_frame(
                            TYPE_ULTRASONIC_STATE,
                            ultrasonic_sequence,
                            simulator.ultrasonic_state_payload(now),
                        )
                    )
                    frame_number = simulator.runtime.ultrasonic_state_sent + 1
                    if (
                        args.bad_ultrasonic_length_every > 0
                        and frame_number % args.bad_ultrasonic_length_every == 0
                    ):
                        frame[6] = 26
                    if (
                        args.corrupt_ultrasonic_crc_every > 0
                        and frame_number % args.corrupt_ultrasonic_crc_every == 0
                    ):
                        frame[-1] ^= 0x01
                    try:
                        transport.send(bytes(frame))
                        simulator.runtime.ultrasonic_state_sent += 1
                        ultrasonic_sequence = (ultrasonic_sequence + 1) & 0xFFFF
                    except OSError as exc:
                        simulator.runtime.tx_errors += 1
                        simulator.warnings.warning(
                            "ultrasonic_tx", now, "ULTRASONIC_STATE send failed: %s", exc
                        )

            if now >= next_stats:
                LOGGER.info("STATS %s", simulator.stats_line(parser_stats))
                next_stats = now + args.stats_interval

            next_due = min(next_base, next_ultrasonic, next_stats)
            timeout = max(0.0, min(0.01, next_due - time.monotonic()))
            chunks = transport.receive(timeout)
            received_at = time.monotonic()
            simulator.update_motion(received_at)
            for frame in frames_from_input(
                chunks, transport.stream, stream_parser, parser_stats
            ):
                simulator.handle_frame(frame, received_at)
            while simulator.pending_responses:
                response = simulator.pending_responses.pop(0)
                try:
                    transport.send(response)
                    simulator.runtime.maintenance_responses += 1
                except OSError as exc:
                    simulator.runtime.tx_errors += 1
                    simulator.warnings.warning(
                        "maintenance_tx",
                        received_at,
                        "maintenance response send failed: %s",
                        exc,
                    )
    finally:
        transport.close()
        LOGGER.info("FINAL_STATS %s", simulator.stats_line(parser_stats))
        LOGGER.info(
            "FINAL_ERRORS payload=%d tx=%d unexpected_udp_peer=%d discarded_bytes=%d",
            simulator.runtime.command_payload_errors,
            simulator.runtime.tx_errors,
            simulator.runtime.unexpected_udp_peer,
            parser_stats.discarded_bytes,
        )
        if args.stats_json is not None:
            output = args.stats_json.expanduser().resolve()
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_text(
                json.dumps(
                    simulator.stats_snapshot(parser_stats),
                    indent=2,
                    sort_keys=True,
                )
                + "\n",
                encoding="utf-8",
            )
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    # The simulator remains importable for the offline fake-controller probe.
    # Direct legacy UDP/serial execution is not an RC1 production entrypoint.
    del argv
    print("legacy fake MCU CLI disabled; use an explicitly isolated test harness", file=sys.stderr)
    return 2


def isolated_legacy_main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_argument_parser()
    args = parser.parse_args(argv)
    validate_arguments(parser, args)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    if struct.calcsize(CMD_FORMAT) != 10:
        raise RuntimeError("internal CMD layout mismatch")
    if struct.calcsize(BASE_STATE_FORMAT) != 64:
        raise RuntimeError("internal BASE_STATE layout mismatch")
    if struct.calcsize(ULTRASONIC_STATE_FORMAT) != 25:
        raise RuntimeError("internal ULTRASONIC_STATE layout mismatch")
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
