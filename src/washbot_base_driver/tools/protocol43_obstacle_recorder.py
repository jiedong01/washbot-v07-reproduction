#!/usr/bin/env python3
"""Record a supervised Protocol 4.3-B obstacle-stop session.

This node is deliberately read-only. It never publishes velocity and must run
beside the user-operated fixed-speed keyboard node.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import signal
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from washbot_msgs.msg import BaseState, UltrasonicState


def uint8_value(value: object) -> int:
    if isinstance(value, (bytes, bytearray)):
        return value[0]
    return int(value)


def json_safe(value: object) -> object:
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {str(key): json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    return value


def command_name(vx: float, wz: float) -> str:
    if vx > 0.0 and abs(wz) < 1.0e-9:
        return "W"
    if vx < 0.0 and abs(wz) < 1.0e-9:
        return "S"
    if wz > 0.0 and abs(vx) < 1.0e-9:
        return "A"
    if wz < 0.0 and abs(vx) < 1.0e-9:
        return "D"
    if vx > 0.0 and wz < 0.0:
        return "E"
    if abs(vx) < 1.0e-9 and abs(wz) < 1.0e-9:
        return "STOP"
    return "OTHER"


RAW_ULTRASONIC_FIELDS = (
    "distance_mm",
    "valid_mask",
    "active_mask",
    "warning_mask",
    "stop_mask",
    "hard_stop_mask",
    "fault_mask",
    "safety_state",
    "forward_limit_mm_s",
    "reverse_limit_mm_s",
    "rotation_limit_mrad_s",
)

HOST_LOCK_DIAGNOSTIC_KEYS = (
    "host_ultrasonic_stop_lock_mask",
    "host_ultrasonic_fault_lock_mask",
)

PROTOCOL_DIAGNOSTIC_KEYS = (
    "protocol_version",
    "session_ready",
    "ultrasonic_ready",
    "motion_allowed",
    "ultrasonic_state_age_s",
    "ultrasonic_valid_mask",
    "ultrasonic_active_mask",
    "ultrasonic_warning_mask",
    "ultrasonic_stop_mask",
    "ultrasonic_hard_stop_mask",
    "ultrasonic_fault_mask",
    "ultrasonic_safety_state",
    "ultrasonic_forward_limit_mm_s",
    "ultrasonic_reverse_limit_mm_s",
    "ultrasonic_rotation_limit_mrad_s",
    *HOST_LOCK_DIAGNOSTIC_KEYS,
    "ultrasonic_last_error",
    "invalid_payloads",
    "host_ultrasonic_blocked_commands",
    "obstacle_stop_active",
    "odometry_state",
    "fault_latched",
)


def ultrasonic_sample(message: UltrasonicState, elapsed: float) -> Dict[str, object]:
    return {
        "t": elapsed,
        "seq": int(message.frame_seq),
        "stamp_ms": int(message.stamp_ms),
        "distance_mm": [int(value) for value in message.distance_mm],
        "valid_mask": uint8_value(message.valid_mask),
        "active_mask": uint8_value(message.active_mask),
        "warning_mask": uint8_value(message.warning_mask),
        "stop_mask": uint8_value(message.stop_mask),
        "hard_stop_mask": uint8_value(message.hard_stop_mask),
        "fault_mask": uint8_value(message.fault_mask),
        "safety_state": uint8_value(message.safety_state),
        "forward_limit_mm_s": int(message.forward_limit_mm_s),
        "reverse_limit_mm_s": int(message.reverse_limit_mm_s),
        "rotation_limit_mrad_s": int(message.rotation_limit_mrad_s),
    }


def protocol_diagnostic_sample(status: object) -> Dict[str, str]:
    values = {str(item.key): str(item.value) for item in status.values}
    selected = {key: values.get(key, "") for key in PROTOCOL_DIAGNOSTIC_KEYS}
    selected["level"] = str(uint8_value(status.level))
    selected["message"] = str(status.message)
    return selected


class Recorder(Node):
    def __init__(self, cmd_topic: str, protocol_version: str = "4.3") -> None:
        super().__init__("protocol43_obstacle_recorder")
        self.started_monotonic = time.monotonic()
        self.started_wall = time.time()
        self.cmd_topic = cmd_topic
        self.protocol_version = protocol_version
        self.commands: List[Dict[str, object]] = []
        self.base_samples: List[Dict[str, object]] = []
        self.ultrasonic_samples: List[Dict[str, object]] = []
        self.diagnostic_changes: List[Dict[str, object]] = []
        self.stop_events: List[Dict[str, object]] = []
        self._last_command: Optional[Tuple[float, float]] = None
        self._last_diagnostics: Optional[Dict[str, str]] = None
        self._last_stop_mask = 0
        self._pending_stop_event: Optional[int] = None
        self.create_subscription(BaseState, "/base/state", self.on_base, 100)
        self.create_subscription(
            UltrasonicState,
            "/base/ultrasonic_state",
            self.on_ultrasonic,
            100,
        )
        self.create_subscription(
            DiagnosticArray, "/diagnostics", self.on_diagnostics, 20
        )

    def elapsed(self) -> float:
        return time.monotonic() - self.started_monotonic

    def record_command(self, vx_mm_s: int, wz_mrad_s: int) -> None:
        # Use the lower controller's echoed command rather than subscribing to
        # the velocity topic. This preserves the mode-26 contract that only
        # base_driver subscribes to /cmd_vel_real_test.
        command = (vx_mm_s / 1000.0, wz_mrad_s / 1000.0)
        if command == self._last_command:
            return
        self._last_command = command
        self.commands.append(
            {
                "t": self.elapsed(),
                "user_command": command_name(*command),
                "linear_x_m_s": command[0],
                "angular_z_rad_s": command[1],
                "source": "BASE_STATE",
            }
        )

    def on_base(self, message: BaseState) -> None:
        sample = {
            "t": self.elapsed(),
            "seq": int(message.frame_seq),
            "stamp_ms": int(message.stamp_ms),
            "cmd_seq_echo": int(message.cmd_seq_echo),
            "vx_command_mm_s": int(message.vx_command_mm_s),
            "wz_command_mrad_s": int(message.wz_command_mrad_s),
            "vx_applied_mm_s": int(message.vx_applied_mm_s),
            "wz_applied_mrad_s": int(message.wz_applied_mrad_s),
            "vx_actual_mm_s": int(message.vx_actual_mm_s),
            "wz_actual_mrad_s": int(message.wz_actual_mrad_s),
            "left_velocity_mm_s": int(message.left_velocity_mm_s),
            "right_velocity_mm_s": int(message.right_velocity_mm_s),
            "control_mode": uint8_value(message.control_mode),
            "safety_state": uint8_value(message.safety_state),
            "status_flags": int(message.status_flags),
            "ultrasonic_stop": bool(
                int(message.status_flags) & BaseState.STATUS_ULTRASONIC_STOP
            ),
            "ultrasonic_fault": bool(
                int(message.status_flags) & BaseState.STATUS_ULTRASONIC_FAULT
            ),
            "ultrasonic_stale": bool(
                int(message.status_flags) & BaseState.STATUS_ULTRASONIC_STALE
            ),
        }
        self.base_samples.append(sample)
        self.record_command(
            int(sample["vx_command_mm_s"]),
            int(sample["wz_command_mrad_s"]),
        )
        if self._pending_stop_event is not None:
            stopped = all(
                sample[key] == 0
                for key in (
                    "vx_applied_mm_s",
                    "wz_applied_mrad_s",
                    "vx_actual_mm_s",
                    "wz_actual_mrad_s",
                    "left_velocity_mm_s",
                    "right_velocity_mm_s",
                )
            )
            if stopped:
                event = self.stop_events[self._pending_stop_event]
                event["actual_zero_t"] = sample["t"]
                event["actual_zero_stamp_ms"] = sample["stamp_ms"]
                event["stop_latency_s"] = (
                    float(sample["t"]) - float(event["trigger_t"])
                )
                self._pending_stop_event = None

    def on_ultrasonic(self, message: UltrasonicState) -> None:
        sample = ultrasonic_sample(message, self.elapsed())
        self.ultrasonic_samples.append(sample)
        stop_mask = int(sample["stop_mask"])
        if stop_mask and not self._last_stop_mask:
            event = {
                "trigger_t": sample["t"],
                "trigger_stamp_ms": sample["stamp_ms"],
                "stop_mask": stop_mask,
                "active_mask": sample["active_mask"],
                "distance_mm": sample["distance_mm"],
                "actual_zero_t": None,
                "actual_zero_stamp_ms": None,
                "stop_latency_s": None,
            }
            self.stop_events.append(event)
            self._pending_stop_event = len(self.stop_events) - 1
        self._last_stop_mask = stop_mask

    def on_diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if not str(status.name).startswith("washbot_base_driver/protocol4"):
                continue
            selected = protocol_diagnostic_sample(status)
            if selected != self._last_diagnostics:
                self._last_diagnostics = selected
                self.diagnostic_changes.append(
                    {"t": self.elapsed(), "values": selected}
                )

    def evidence(self) -> Dict[str, object]:
        stop_masks = sorted(
            {int(sample["stop_mask"]) for sample in self.ultrasonic_samples}
        )
        active_masks = sorted(
            {int(sample["active_mask"]) for sample in self.ultrasonic_samples}
        )
        direction_masks = {
            "forward": "0x03",
            "reverse": "0x0C",
            "rotation": "0x0F",
            "mixed": "0x0F",
        }
        if self.protocol_version == "5.0":
            direction_masks = {
                "forward": "0x06",
                "reverse": "FORBIDDEN_NO_VERIFIED_REAR_SAFETY_SOURCE",
                "rotation": "0x0F",
                "mixed": "0x0F",
            }
        return {
            "schema": "washbot.protocol43b.supervised.v1",
            "result": "SUPERVISED_RECORD_REQUIRES_REVIEW",
            "motion_pass_is_never_inferred_automatically": True,
            "protocol_version": self.protocol_version,
            "started_unix_s": self.started_wall,
            "duration_s": self.elapsed(),
            "cmd_topic": self.cmd_topic,
            "limits": {"linear_m_s": 0.05, "angular_rad_s": 0.10},
            "formal_direction_masks": direction_masks,
            "field_contract": {
                "raw_ultrasonic_fields": list(RAW_ULTRASONIC_FIELDS),
                "host_lock_diagnostic_fields": list(HOST_LOCK_DIAGNOSTIC_KEYS),
                "diagnostic_fields": list(PROTOCOL_DIAGNOSTIC_KEYS),
            },
            "summary": {
                "command_changes": len(self.commands),
                "base_samples": len(self.base_samples),
                "ultrasonic_samples": len(self.ultrasonic_samples),
                "diagnostic_changes": len(self.diagnostic_changes),
                "stop_events": len(self.stop_events),
                "observed_active_masks": [f"0x{value:02X}" for value in active_masks],
                "observed_stop_masks": [f"0x{value:02X}" for value in stop_masks],
            },
            "commands": self.commands,
            "stop_events": self.stop_events,
            "base_state": self.base_samples,
            "ultrasonic_state": self.ultrasonic_samples,
            "diagnostic_changes": self.diagnostic_changes,
        }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cmd-topic", default="/cmd_vel_real_test")
    parser.add_argument(
        "--protocol-version", choices=("4.3", "5.0"), default="4.3"
    )
    parser.add_argument("--output", type=pathlib.Path, required=True)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = Recorder(args.cmd_topic, args.protocol_version)

    def stop(_signum: int, _frame: object) -> None:
        if rclpy.ok():
            rclpy.shutdown()

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, stop)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(
            json.dumps(json_safe(node.evidence()), indent=2, sort_keys=True),
            encoding="utf-8",
        )
        print(f"Protocol 4.3-B evidence: {args.output}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
