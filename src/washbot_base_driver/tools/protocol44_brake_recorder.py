#!/usr/bin/env python3
"""Record read-only Protocol 4.4 STOP, QUICK_STOP, and DISABLE trials."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import pathlib
import signal
import time
from typing import Dict, List, Optional, Sequence

import rclpy
from rclpy.node import Node
from washbot_msgs.msg import BaseLinkState, BaseState


RESULT_REQUIRES_REVIEW = "SUPERVISED_RECORD_REQUIRES_REVIEW"
MODES = {0: "STOP", 1: "VELOCITY", 2: "QUICK_STOP", 3: "DISABLE"}
PROTECTIVE_MODES = (0, 2, 3)


def uint8_value(value: object) -> int:
    if isinstance(value, (bytes, bytearray)):
        return value[0]
    return int(value)


def content_hash(report: Dict[str, object]) -> str:
    payload = dict(report)
    payload.pop("content_sha256", None)
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def base_sample(message: BaseState, elapsed: float) -> Dict[str, object]:
    return {
        "t": elapsed,
        "frame_seq": int(message.frame_seq),
        "stamp_ms": int(message.stamp_ms),
        "x_mm": int(message.x_mm),
        "y_mm": int(message.y_mm),
        "yaw_mrad": int(message.yaw_mrad),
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


def actual_stopped(sample: Dict[str, object]) -> bool:
    return (
        abs(int(sample["vx_actual_mm_s"])) <= 5
        and abs(int(sample["wz_actual_mrad_s"])) <= 10
        and abs(int(sample["left_velocity_mm_s"])) <= 5
        and abs(int(sample["right_velocity_mm_s"])) <= 5
    )


def moving(sample: Dict[str, object]) -> bool:
    return (
        abs(int(sample["vx_actual_mm_s"])) > 10
        or abs(int(sample["wz_actual_mrad_s"])) > 20
        or abs(int(sample["left_velocity_mm_s"])) > 10
        or abs(int(sample["right_velocity_mm_s"])) > 10
    )


def finalize_event(samples: List[Dict[str, object]]) -> Dict[str, object]:
    first = samples[0]
    last = samples[-1]
    peak_linear_decel = 0.0
    peak_angular_decel = 0.0
    for previous, current in zip(samples, samples[1:]):
        delta_t = float(current["t"]) - float(previous["t"])
        if delta_t <= 0.0:
            continue
        linear_drop = (
            abs(int(previous["vx_actual_mm_s"]))
            - abs(int(current["vx_actual_mm_s"]))
        ) / 1000.0
        angular_drop = (
            abs(int(previous["wz_actual_mrad_s"]))
            - abs(int(current["wz_actual_mrad_s"]))
        ) / 1000.0
        peak_linear_decel = max(peak_linear_decel, linear_drop / delta_t)
        peak_angular_decel = max(peak_angular_decel, angular_drop / delta_t)
    delta_x = int(last["x_mm"]) - int(first["x_mm"])
    delta_y = int(last["y_mm"]) - int(first["y_mm"])
    return {
        "mode": MODES.get(int(first["control_mode"]), "UNKNOWN"),
        "trigger_t": float(first["t"]),
        "zero_t": float(last["t"]),
        "stop_duration_s": float(last["t"]) - float(first["t"]),
        "stop_distance_m": math.hypot(delta_x, delta_y) / 1000.0,
        "yaw_change_rad": abs(
            int(last["yaw_mrad"]) - int(first["yaw_mrad"])
        ) / 1000.0,
        "entry_vx_m_s": abs(int(first["vx_actual_mm_s"])) / 1000.0,
        "entry_wz_rad_s": abs(int(first["wz_actual_mrad_s"])) / 1000.0,
        "peak_linear_decel_m_s2": peak_linear_decel,
        "peak_angular_decel_rad_s2": peak_angular_decel,
        "sample_count": len(samples),
        "motor_enabled_at_zero": bool(
            int(last["status_flags"]) & BaseState.STATUS_MOTOR_ENABLED
        ),
        "brake_active_at_zero": bool(
            int(last["status_flags"]) & BaseState.STATUS_BRAKE_ACTIVE
        ),
    }


class BrakeEventAnalyzer:
    """Extract mode-edge braking events without issuing commands."""

    def __init__(self) -> None:
        self.previous: Optional[Dict[str, object]] = None
        self.pending: List[Dict[str, object]] = []
        self.zero_frames = 0
        self.events: List[Dict[str, object]] = []

    def observe(self, sample: Dict[str, object]) -> None:
        mode = int(sample["control_mode"])
        previous_mode = (
            int(self.previous["control_mode"])
            if self.previous is not None
            else mode
        )
        if (
            not self.pending
            and mode in PROTECTIVE_MODES
            and previous_mode == 1
            and self.previous is not None
            and moving(self.previous)
        ):
            trigger = dict(self.previous)
            trigger["control_mode"] = mode
            self.pending = [trigger, sample]
            self.zero_frames = 1 if actual_stopped(sample) else 0
        elif self.pending:
            self.pending.append(sample)
            self.zero_frames = self.zero_frames + 1 if actual_stopped(sample) else 0
            if self.zero_frames >= 3:
                self.events.append(finalize_event(self.pending))
                self.pending = []
                self.zero_frames = 0
        self.previous = sample


class Recorder(Node):
    """Capture raw base/link state and inferred brake events only."""

    def __init__(self, metadata: Dict[str, object]) -> None:
        super().__init__("protocol44_brake_recorder")
        self.started_monotonic = time.monotonic()
        self.started_unix_s = time.time()
        self.metadata = metadata
        self.base_state: List[Dict[str, object]] = []
        self.link_transitions: List[Dict[str, object]] = []
        self.analyzer = BrakeEventAnalyzer()
        self._last_link: Optional[tuple] = None
        self.create_subscription(BaseState, "/base/state", self.on_base, 200)
        self.create_subscription(
            BaseLinkState, "/base/link_state", self.on_link, 100
        )

    def elapsed(self) -> float:
        return time.monotonic() - self.started_monotonic

    def on_base(self, message: BaseState) -> None:
        sample = base_sample(message, self.elapsed())
        self.base_state.append(sample)
        self.analyzer.observe(sample)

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
        report: Dict[str, object] = {
            "schema": "washbot.protocol44.step42-brake-record.v1",
            "result": RESULT_REQUIRES_REVIEW,
            "motion_pass_is_never_inferred_automatically": True,
            "read_only_recorder": True,
            "publishes_velocity": False,
            "started_unix_s": self.started_unix_s,
            "duration_s": self.elapsed(),
            "metadata": self.metadata,
            "summary": {
                "base_samples": len(self.base_state),
                "link_transitions": len(self.link_transitions),
                "brake_events": len(self.analyzer.events),
                "observed_modes": sorted(
                    {
                        MODES.get(int(sample["control_mode"]), "UNKNOWN")
                        for sample in self.base_state
                    }
                ),
            },
            "brake_events": self.analyzer.events,
            "base_state": self.base_state,
            "link_state": self.link_transitions,
        }
        report["content_sha256"] = content_hash(report)
        return report


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--surface", choices=("dry", "wet"), required=True)
    parser.add_argument(
        "--load-state", choices=("unloaded", "loaded"), required=True
    )
    parser.add_argument(
        "--direction",
        choices=("forward", "reverse", "rotate_left", "rotate_right"),
        required=True,
    )
    parser.add_argument(
        "--requested-mode", choices=("STOP", "QUICK_STOP", "DISABLE"),
        required=True,
    )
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
        "surface": args.surface,
        "load_state": args.load_state,
        "direction": args.direction,
        "requested_mode": args.requested_mode,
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
        print(f"Protocol 4.4 brake record: {args.output}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
