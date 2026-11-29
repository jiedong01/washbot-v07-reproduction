#!/usr/bin/env python3
"""Record read-only Protocol 4.4 advanced ultrasonic calibration trials."""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import signal
import time
from typing import Dict, List, Optional, Sequence

import rclpy
from rclpy.node import Node
from washbot_msgs.msg import BaseLinkState, BaseState, UltrasonicState


RESULT_REQUIRES_REVIEW = "SUPERVISED_RECORD_REQUIRES_REVIEW"


def uint8_value(value: object) -> int:
    if isinstance(value, (bytes, bytearray)):
        return value[0]
    return int(value)


def content_hash(report: Dict[str, object]) -> str:
    payload = dict(report)
    payload.pop("content_sha256", None)
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def ultrasonic_sample(
    message: UltrasonicState, elapsed: float
) -> Dict[str, object]:
    return {
        "t": elapsed,
        "frame_seq": int(message.frame_seq),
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


def base_sample(message: BaseState, elapsed: float) -> Dict[str, object]:
    return {
        "t": elapsed,
        "stamp_ms": int(message.stamp_ms),
        "vx_actual_mm_s": int(message.vx_actual_mm_s),
        "wz_actual_mrad_s": int(message.wz_actual_mrad_s),
        "left_velocity_mm_s": int(message.left_velocity_mm_s),
        "right_velocity_mm_s": int(message.right_velocity_mm_s),
        "control_mode": uint8_value(message.control_mode),
        "safety_state": uint8_value(message.safety_state),
        "status_flags": int(message.status_flags),
    }


def protective(sample: Dict[str, object]) -> bool:
    return any(
        int(sample[key]) != 0
        for key in ("stop_mask", "hard_stop_mask", "fault_mask")
    )


class UltrasonicAnalyzer:
    """Track mask/limit transitions and recovery stability."""

    def __init__(self) -> None:
        self.events: List[Dict[str, object]] = []
        self.previous_identity: Optional[tuple] = None
        self.recovery_frames = 0
        self.maximum_recovery_frames = 0
        self.recovery_jitter_count = 0
        self.was_protective = False

    def observe(self, sample: Dict[str, object]) -> None:
        identity = tuple(
            sample[key]
            for key in (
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
        )
        if identity != self.previous_identity:
            self.events.append(
                {
                    "t": sample["t"],
                    "active_mask": sample["active_mask"],
                    "warning_mask": sample["warning_mask"],
                    "stop_mask": sample["stop_mask"],
                    "hard_stop_mask": sample["hard_stop_mask"],
                    "fault_mask": sample["fault_mask"],
                    "safety_state": sample["safety_state"],
                    "limits_mm_s_mrad_s": [
                        sample["forward_limit_mm_s"],
                        sample["reverse_limit_mm_s"],
                        sample["rotation_limit_mrad_s"],
                    ],
                }
            )
            self.previous_identity = identity
        is_protective = protective(sample)
        if self.was_protective and not is_protective:
            self.recovery_frames = 1
        elif self.recovery_frames and not is_protective:
            self.recovery_frames += 1
            self.maximum_recovery_frames = max(
                self.maximum_recovery_frames, self.recovery_frames
            )
        elif self.recovery_frames and is_protective:
            self.recovery_jitter_count += 1
            self.recovery_frames = 0
        self.was_protective = is_protective


class Recorder(Node):
    """Capture ultrasonic, base, and link state without publishing commands."""

    def __init__(self, metadata: Dict[str, object]) -> None:
        super().__init__("protocol44_ultrasonic_recorder")
        self.started_monotonic = time.monotonic()
        self.started_unix_s = time.time()
        self.metadata = metadata
        self.ultrasonic_state: List[Dict[str, object]] = []
        self.base_state: List[Dict[str, object]] = []
        self.link_transitions: List[Dict[str, object]] = []
        self.analyzer = UltrasonicAnalyzer()
        self._last_link: Optional[tuple] = None
        self.create_subscription(
            UltrasonicState,
            "/base/ultrasonic_state",
            self.on_ultrasonic,
            200,
        )
        self.create_subscription(BaseState, "/base/state", self.on_base, 200)
        self.create_subscription(
            BaseLinkState, "/base/link_state", self.on_link, 100
        )

    def elapsed(self) -> float:
        return time.monotonic() - self.started_monotonic

    def on_ultrasonic(self, message: UltrasonicState) -> None:
        sample = ultrasonic_sample(message, self.elapsed())
        self.ultrasonic_state.append(sample)
        self.analyzer.observe(sample)

    def on_base(self, message: BaseState) -> None:
        self.base_state.append(base_sample(message, self.elapsed()))

    def on_link(self, message: BaseLinkState) -> None:
        sample = {
            "t": self.elapsed(),
            "state": uint8_value(message.state),
            "session_id": int(message.session_id),
            "boot_id": int(message.boot_id),
            "motion_allowed": bool(message.motion_allowed),
            "reason": str(message.reason),
        }
        identity = tuple(sample[key] for key in sample if key != "t")
        if identity != self._last_link:
            self._last_link = identity
            self.link_transitions.append(sample)

    def evidence(self) -> Dict[str, object]:
        warning_limits = sorted(
            {
                (
                    int(sample["forward_limit_mm_s"]),
                    int(sample["reverse_limit_mm_s"]),
                    int(sample["rotation_limit_mrad_s"]),
                )
                for sample in self.ultrasonic_state
                if int(sample["warning_mask"]) != 0
            }
        )
        maximum_actual = {
            "vx_mm_s": max(
                (
                    abs(int(sample["vx_actual_mm_s"]))
                    for sample in self.base_state
                ),
                default=0,
            ),
            "wz_mrad_s": max(
                (
                    abs(int(sample["wz_actual_mrad_s"]))
                    for sample in self.base_state
                ),
                default=0,
            ),
        }
        report: Dict[str, object] = {
            "schema": "washbot.protocol44.step42-ultrasonic-record.v1",
            "result": RESULT_REQUIRES_REVIEW,
            "motion_pass_is_never_inferred_automatically": True,
            "read_only_recorder": True,
            "publishes_velocity": False,
            "started_unix_s": self.started_unix_s,
            "duration_s": self.elapsed(),
            "metadata": self.metadata,
            "summary": {
                "ultrasonic_samples": len(self.ultrasonic_state),
                "base_samples": len(self.base_state),
                "link_transitions": len(self.link_transitions),
                "state_events": len(self.analyzer.events),
                "warning_samples": sum(
                    int(sample["warning_mask"]) != 0
                    for sample in self.ultrasonic_state
                ),
                "stop_samples": sum(
                    int(sample["stop_mask"]) != 0
                    for sample in self.ultrasonic_state
                ),
                "hard_stop_samples": sum(
                    int(sample["hard_stop_mask"]) != 0
                    for sample in self.ultrasonic_state
                ),
                "fault_samples": sum(
                    int(sample["fault_mask"]) != 0
                    for sample in self.ultrasonic_state
                ),
                "warning_limits": [list(value) for value in warning_limits],
                "recovery_jitter_count": self.analyzer.recovery_jitter_count,
                "maximum_recovery_frames": (
                    self.analyzer.maximum_recovery_frames
                ),
                "maximum_actual_abs": maximum_actual,
            },
            "state_events": self.analyzer.events,
            "ultrasonic_state": self.ultrasonic_state,
            "base_state": self.base_state,
            "link_state": self.link_transitions,
        }
        report["content_sha256"] = content_hash(report)
        return report


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument(
        "--direction",
        choices=("forward", "reverse", "rotate_left", "rotate_right"),
        required=True,
    )
    parser.add_argument("--surface", choices=("dry", "wet"), required=True)
    parser.add_argument("--material", required=True)
    parser.add_argument("--obstacle-id", required=True)
    parser.add_argument("--target-speed", type=float, required=True)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--supervised", action="store_true")
    parser.add_argument("--hardware-id", default="LOCAL_FAKE")
    parser.add_argument("--lower-firmware-id", default="LOCAL_FAKE")
    parser.add_argument("--operator", default="LOCAL_TEST")
    return parser


def validate_args(
    args: argparse.Namespace, parser: argparse.ArgumentParser
) -> None:
    if args.target_speed <= 0.0:
        parser.error("--target-speed must be positive")
    if args.real_hardware and not args.supervised:
        parser.error("real hardware recording requires --supervised")
    if args.real_hardware and (
        args.hardware_id == "LOCAL_FAKE"
        or args.lower_firmware_id == "LOCAL_FAKE"
        or args.operator == "LOCAL_TEST"
    ):
        parser.error("real hardware recording requires explicit identities")


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    validate_args(args, parser)
    metadata = {
        "scenario_id": args.scenario_id,
        "direction": args.direction,
        "surface": args.surface,
        "material": args.material,
        "obstacle_id": args.obstacle_id,
        "target_speed": args.target_speed,
        "real_hardware": args.real_hardware,
        "real_motion": args.real_hardware,
        "supervised": args.supervised,
        "hardware_id": args.hardware_id,
        "lower_firmware_id": args.lower_firmware_id,
        "operator": args.operator,
    }
    rclpy.init()
    node = Recorder(metadata)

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
            json.dumps(node.evidence(), indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        print(f"Protocol 4.4 ultrasonic record: {args.output}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
