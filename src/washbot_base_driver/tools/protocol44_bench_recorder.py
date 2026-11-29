#!/usr/bin/env python3
"""Record a read-only Protocol 4.4 step 4.1 bench session."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import pathlib
import signal
import time
from typing import Dict, List, Optional, Sequence, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from washbot_msgs.msg import BaseLinkState, BaseState, MotionInhibit


RESULT_REQUIRES_REVIEW = "SUPERVISED_RECORD_REQUIRES_REVIEW"
SAFE_ISOLATION_METHODS = (
    "fake",
    "wheels_raised",
    "drive_disabled",
    "mechanically_disconnected",
)
ACTUAL_VELOCITY_FIELDS = (
    "vx_actual_mm_s",
    "wz_actual_mrad_s",
    "left_velocity_mm_s",
    "right_velocity_mm_s",
)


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


def content_hash(report: Dict[str, object]) -> str:
    payload = dict(report)
    payload.pop("content_sha256", None)
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def classify_sequence(previous: int, current: int) -> Tuple[str, int]:
    delta = (current - previous) & 0xFFFF
    if delta == 0:
        return "duplicate", delta
    if delta <= 0x7FFF:
        return ("wrap" if current < previous else "new"), delta
    return "old", delta


def base_sample(message: BaseState, elapsed: float) -> Dict[str, object]:
    return {
        "t": elapsed,
        "frame_seq": int(message.frame_seq),
        "boot_id": int(message.boot_id),
        "session_id_echo": int(message.session_id_echo),
        "cmd_seq_echo": int(message.cmd_seq_echo),
        "stamp_ms": int(message.stamp_ms),
        "cmd_age_ms": int(message.cmd_age_ms),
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
    }


def link_sample(message: BaseLinkState, elapsed: float) -> Dict[str, object]:
    return {
        "t": elapsed,
        "state": uint8_value(message.state),
        "transport_connected": bool(message.transport_connected),
        "base_state_fresh": bool(message.base_state_fresh),
        "ultrasonic_state_fresh": bool(message.ultrasonic_state_fresh),
        "session_ready": bool(message.session_ready),
        "motion_allowed": bool(message.motion_allowed),
        "upper_layer_inhibit": bool(message.upper_layer_inhibit),
        "session_id": int(message.session_id),
        "boot_id": int(message.boot_id),
        "last_tx_seq": int(message.last_tx_seq),
        "cmd_seq_echo": int(message.cmd_seq_echo),
        "requested_control_mode": uint8_value(message.requested_control_mode),
        "observed_control_mode": uint8_value(message.observed_control_mode),
        "safety_state": uint8_value(message.safety_state),
        "status_flags": int(message.status_flags),
        "reason": str(message.reason),
    }


def inhibit_sample(message: MotionInhibit, elapsed: float) -> Dict[str, object]:
    return {
        "t": elapsed,
        "inhibited": bool(message.inhibited),
        "allowed": bool(message.allowed),
        "generation": int(message.generation),
        "reason_code": uint8_value(message.reason_code),
        "reason": str(message.reason),
        "policy_allowed": bool(message.policy_allowed),
        "policy_reason_code": uint8_value(message.policy_reason_code),
        "policy_reason": str(message.policy_reason),
        "output_enabled": bool(message.output_enabled),
        "link_state": uint8_value(message.link_state),
        "boot_id": int(message.boot_id),
        "session_id": int(message.session_id),
        "safety_state": uint8_value(message.safety_state),
        "status_flags": int(message.status_flags),
        "rearm_required": bool(message.rearm_required),
    }


class Recorder(Node):
    """Subscribe to step 4.1 state only and preserve raw state transitions."""

    def __init__(
        self,
        real_hardware: bool,
        isolation_method: str,
        hardware_id: str,
        lower_firmware_id: str,
        software_baseline: str,
        duration_s: Optional[float],
    ) -> None:
        super().__init__("protocol44_bench_recorder")
        self.started_monotonic = time.monotonic()
        self.started_unix_s = time.time()
        self.real_hardware = real_hardware
        self.isolation_method = isolation_method
        self.hardware_id = hardware_id
        self.lower_firmware_id = lower_firmware_id
        self.software_baseline = software_baseline
        self.base_state: List[Dict[str, object]] = []
        self.link_state: List[Dict[str, object]] = []
        self.motion_inhibit: List[Dict[str, object]] = []
        self.diagnostic_changes: List[Dict[str, object]] = []
        self.sequence_events: List[Dict[str, object]] = []
        self._last_base_sequence: Optional[int] = None
        self._last_link: Optional[Tuple[object, ...]] = None
        self._last_inhibit: Optional[Tuple[object, ...]] = None
        self._last_diagnostics: Dict[str, Dict[str, object]] = {}
        self.create_subscription(BaseState, "/base/state", self.on_base, 200)
        self.create_subscription(
            BaseLinkState, "/base/link_state", self.on_link, 100
        )
        self.create_subscription(
            MotionInhibit, "/motion_gate/inhibit", self.on_inhibit, 100
        )
        self.create_subscription(
            DiagnosticArray, "/diagnostics", self.on_diagnostics, 100
        )
        if duration_s is not None:
            self.create_timer(duration_s, self.stop_after_duration)

    def elapsed(self) -> float:
        return time.monotonic() - self.started_monotonic

    def stop_after_duration(self) -> None:
        if rclpy.ok():
            rclpy.shutdown()

    def on_base(self, message: BaseState) -> None:
        sample = base_sample(message, self.elapsed())
        sequence = int(sample["frame_seq"])
        if self._last_base_sequence is not None:
            classification, delta = classify_sequence(
                self._last_base_sequence, sequence
            )
            if classification != "new" or delta != 1:
                self.sequence_events.append(
                    {
                        "t": sample["t"],
                        "previous": self._last_base_sequence,
                        "current": sequence,
                        "classification": classification,
                        "delta": delta,
                    }
                )
            if classification in ("new", "wrap"):
                self._last_base_sequence = sequence
        else:
            self._last_base_sequence = sequence
        self.base_state.append(sample)

    def on_link(self, message: BaseLinkState) -> None:
        sample = link_sample(message, self.elapsed())
        identity = tuple(sample[key] for key in sample if key != "t")
        if identity != self._last_link:
            self._last_link = identity
            self.link_state.append(sample)

    def on_inhibit(self, message: MotionInhibit) -> None:
        sample = inhibit_sample(message, self.elapsed())
        identity = tuple(sample[key] for key in sample if key != "t")
        if identity != self._last_inhibit:
            self._last_inhibit = identity
            self.motion_inhibit.append(sample)

    def on_diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            name = str(status.name)
            if not (
                name.startswith("washbot_base_driver/")
                or name.startswith("washbot_bringup/")
            ):
                continue
            sample = {
                "level": uint8_value(status.level),
                "message": str(status.message),
                "hardware_id": str(status.hardware_id),
                "values": {
                    str(item.key): str(item.value) for item in status.values
                },
            }
            if sample != self._last_diagnostics.get(name):
                self._last_diagnostics[name] = sample
                self.diagnostic_changes.append(
                    {"t": self.elapsed(), "name": name, **sample}
                )

    def evidence(self) -> Dict[str, object]:
        maximum_actual = {
            field: max(
                (abs(int(sample[field])) for sample in self.base_state),
                default=0,
            )
            for field in ACTUAL_VELOCITY_FIELDS
        }
        nonzero_actual_samples = sum(
            any(int(sample[field]) != 0 for field in ACTUAL_VELOCITY_FIELDS)
            for sample in self.base_state
        )
        sequence_counts = {
            name: sum(
                event["classification"] == name
                for event in self.sequence_events
            )
            for name in ("duplicate", "old", "wrap")
        }
        report: Dict[str, object] = {
            "schema": "washbot.protocol44.step41-bench-record.v1",
            "result": RESULT_REQUIRES_REVIEW,
            "motion_pass_is_never_inferred_automatically": True,
            "started_unix_s": self.started_unix_s,
            "duration_s": self.elapsed(),
            "real_hardware": self.real_hardware,
            "real_motion": False,
            "mechanical_isolation_confirmed": (
                self.isolation_method in SAFE_ISOLATION_METHODS
            ),
            "isolation_method": self.isolation_method,
            "hardware_id": self.hardware_id,
            "lower_firmware_id": self.lower_firmware_id,
            "software_baseline": self.software_baseline,
            "safety_contract": {
                "read_only_recorder": True,
                "publishes_velocity": False,
                "command_topic": "/protocol44/joint_bench/base_cmd",
                "motion_gate_output_enabled": False,
                "final_motion_chain_ready": False,
            },
            "summary": {
                "base_samples": len(self.base_state),
                "link_transitions": len(self.link_state),
                "inhibit_transitions": len(self.motion_inhibit),
                "diagnostic_changes": len(self.diagnostic_changes),
                "sequence_events": len(self.sequence_events),
                "sequence_classifications": sequence_counts,
                "boot_ids": sorted(
                    {int(sample["boot_id"]) for sample in self.base_state}
                ),
                "session_ids": sorted(
                    {
                        int(sample["session_id_echo"])
                        for sample in self.base_state
                    }
                ),
                "link_states": sorted(
                    {int(sample["state"]) for sample in self.link_state}
                ),
                "maximum_actual_abs": maximum_actual,
                "nonzero_actual_samples": nonzero_actual_samples,
                "maximum_cmd_age_ms": max(
                    (
                        int(sample["cmd_age_ms"])
                        for sample in self.base_state
                    ),
                    default=0,
                ),
            },
            "sequence_events": self.sequence_events,
            "base_state": self.base_state,
            "link_state": self.link_state,
            "motion_inhibit": self.motion_inhibit,
            "diagnostic_changes": self.diagnostic_changes,
        }
        report["content_sha256"] = content_hash(report)
        return report


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--duration", type=float)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument(
        "--isolation-method", choices=SAFE_ISOLATION_METHODS, default="fake"
    )
    parser.add_argument("--hardware-id", default="LOCAL_FAKE")
    parser.add_argument("--lower-firmware-id", default="LOCAL_FAKE")
    parser.add_argument("--software-baseline", default="local-worktree")
    return parser


def validate_args(
    args: argparse.Namespace, parser: argparse.ArgumentParser
) -> None:
    if args.duration is not None and args.duration <= 0.0:
        parser.error("--duration must be positive")
    if args.real_hardware and args.isolation_method == "fake":
        parser.error("real hardware requires a physical isolation method")
    if not args.real_hardware and args.isolation_method != "fake":
        parser.error("non-hardware recording must use isolation method fake")
    if not str(args.hardware_id).strip():
        parser.error("--hardware-id must not be empty")
    if not str(args.lower_firmware_id).strip():
        parser.error("--lower-firmware-id must not be empty")


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    validate_args(args, parser)
    rclpy.init()
    node = Recorder(
        real_hardware=args.real_hardware,
        isolation_method=args.isolation_method,
        hardware_id=args.hardware_id,
        lower_firmware_id=args.lower_firmware_id,
        software_baseline=args.software_baseline,
        duration_s=args.duration,
    )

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
            json.dumps(json_safe(node.evidence()), indent=2, sort_keys=True)
            + "\n",
            encoding="utf-8",
        )
        print(f"Protocol 4.4 step 4.1 record: {args.output}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
