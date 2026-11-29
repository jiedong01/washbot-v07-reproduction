#!/usr/bin/env python3
"""Record a read-only Protocol 4.4 maintenance bench campaign."""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import signal
import time
from typing import Dict, List, Optional, Sequence, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from washbot_msgs.msg import BaseLinkState, BaseMaintenanceStatus, BaseState


RESULT_REQUIRES_REVIEW = "SUPERVISED_RECORD_REQUIRES_REVIEW"
SAFE_ISOLATION_METHODS = (
    "fake",
    "wheels_raised",
    "drive_disabled",
    "mechanically_disconnected",
)


def uint8_value(value: object) -> int:
    if isinstance(value, (bytes, bytearray)):
        return value[0]
    return int(value)


def content_hash(report: Dict[str, object]) -> str:
    payload = dict(report)
    payload.pop("content_sha256", None)
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def maintenance_sample(
    message: BaseMaintenanceStatus, elapsed: float
) -> Dict[str, object]:
    return {
        "t": elapsed,
        "state": uint8_value(message.state),
        "active": bool(message.active),
        "transaction_id": int(message.transaction_id),
        "request_type": uint8_value(message.request_type),
        "param_id": int(message.param_id),
        "attempt": uint8_value(message.attempt),
        "max_attempts": uint8_value(message.max_attempts),
        "result_code": uint8_value(message.result_code),
        "error_code": int(message.error_code),
        "parameter_version": int(message.parameter_version),
        "completed_transactions": int(message.completed_transactions),
        "failed_transactions": int(message.failed_transactions),
        "retries": int(message.retries),
        "late_or_mismatched_responses": int(
            message.late_or_mismatched_responses
        ),
        "message": str(message.message),
    }


def base_sample(message: BaseState, elapsed: float) -> Dict[str, object]:
    return {
        "t": elapsed,
        "frame_seq": int(message.frame_seq),
        "boot_id": int(message.boot_id),
        "session_id_echo": int(message.session_id_echo),
        "cmd_seq_echo": int(message.cmd_seq_echo),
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
        "session_ready": bool(message.session_ready),
        "motion_allowed": bool(message.motion_allowed),
        "upper_layer_inhibit": bool(message.upper_layer_inhibit),
        "session_id": int(message.session_id),
        "boot_id": int(message.boot_id),
        "requested_control_mode": uint8_value(
            message.requested_control_mode
        ),
        "observed_control_mode": uint8_value(message.observed_control_mode),
        "safety_state": uint8_value(message.safety_state),
        "status_flags": int(message.status_flags),
        "reason": str(message.reason),
    }


class Recorder(Node):
    """Subscribe to maintenance and base state without issuing operations."""

    def __init__(
        self,
        metadata: Dict[str, object],
        duration_s: Optional[float],
    ) -> None:
        super().__init__("protocol44_maintenance_recorder")
        self.started_monotonic = time.monotonic()
        self.started_unix_s = time.time()
        self.metadata = metadata
        self.maintenance: List[Dict[str, object]] = []
        self.base: List[Dict[str, object]] = []
        self.link: List[Dict[str, object]] = []
        self.diagnostics: List[Dict[str, object]] = []
        self._last_maintenance: Optional[Tuple[object, ...]] = None
        self._last_link: Optional[Tuple[object, ...]] = None
        self._last_diagnostics: Dict[str, Dict[str, object]] = {}
        self.create_subscription(
            BaseMaintenanceStatus,
            "/base/maintenance_status",
            self.on_maintenance,
            100,
        )
        self.create_subscription(BaseState, "/base/state", self.on_base, 200)
        self.create_subscription(
            BaseLinkState, "/base/link_state", self.on_link, 100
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

    def on_maintenance(self, message: BaseMaintenanceStatus) -> None:
        sample = maintenance_sample(message, self.elapsed())
        identity = tuple(sample[key] for key in sample if key != "t")
        if identity != self._last_maintenance:
            self._last_maintenance = identity
            self.maintenance.append(sample)

    def on_base(self, message: BaseState) -> None:
        self.base.append(base_sample(message, self.elapsed()))

    def on_link(self, message: BaseLinkState) -> None:
        sample = link_sample(message, self.elapsed())
        identity = tuple(sample[key] for key in sample if key != "t")
        if identity != self._last_link:
            self._last_link = identity
            self.link.append(sample)

    def on_diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if not str(status.name).startswith("washbot_base_driver/"):
                continue
            sample = {
                "level": uint8_value(status.level),
                "message": str(status.message),
                "hardware_id": str(status.hardware_id),
                "values": {
                    str(item.key): str(item.value) for item in status.values
                },
            }
            if sample != self._last_diagnostics.get(str(status.name)):
                self._last_diagnostics[str(status.name)] = sample
                self.diagnostics.append(
                    {"t": self.elapsed(), "name": str(status.name), **sample}
                )

    def evidence(self) -> Dict[str, object]:
        velocity_fields = (
            "vx_actual_mm_s",
            "wz_actual_mrad_s",
            "left_velocity_mm_s",
            "right_velocity_mm_s",
        )
        nonzero_samples = sum(
            any(int(sample[field]) != 0 for field in velocity_fields)
            for sample in self.base
        )
        report: Dict[str, object] = {
            "schema": "washbot.protocol44.step43-maintenance-record.v1",
            "result": RESULT_REQUIRES_REVIEW,
            "maintenance_pass_is_never_inferred_automatically": True,
            "read_only_recorder": True,
            "publishes_velocity": False,
            "invokes_maintenance_services": False,
            "controls_power": False,
            "started_unix_s": self.started_unix_s,
            "duration_s": self.elapsed(),
            "metadata": self.metadata,
            "summary": {
                "maintenance_transitions": len(self.maintenance),
                "base_samples": len(self.base),
                "link_transitions": len(self.link),
                "diagnostic_changes": len(self.diagnostics),
                "boot_ids": sorted(
                    {int(sample["boot_id"]) for sample in self.base}
                ),
                "parameter_versions": sorted(
                    {
                        int(sample["parameter_version"])
                        for sample in self.maintenance
                        if int(sample["parameter_version"]) != 0
                    }
                ),
                "completed_transactions_max": max(
                    (
                        int(sample["completed_transactions"])
                        for sample in self.maintenance
                    ),
                    default=0,
                ),
                "failed_transactions_max": max(
                    (
                        int(sample["failed_transactions"])
                        for sample in self.maintenance
                    ),
                    default=0,
                ),
                "retries_max": max(
                    (int(sample["retries"]) for sample in self.maintenance),
                    default=0,
                ),
                "nonzero_actual_velocity_samples": nonzero_samples,
            },
            "maintenance_status": self.maintenance,
            "base_state": self.base,
            "link_state": self.link,
            "diagnostic_changes": self.diagnostics,
        }
        report["content_sha256"] = content_hash(report)
        return report


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--campaign-id", required=True)
    parser.add_argument("--duration", type=float)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--supervised", action="store_true")
    parser.add_argument(
        "--isolation-method", choices=SAFE_ISOLATION_METHODS, default="fake"
    )
    parser.add_argument("--hardware-id", default="LOCAL_FAKE")
    parser.add_argument("--lower-firmware-id", default="LOCAL_FAKE")
    parser.add_argument("--software-baseline", default="local-worktree")
    parser.add_argument("--operator", default="LOCAL_TEST")
    return parser


def validate_args(
    args: argparse.Namespace, parser: argparse.ArgumentParser
) -> None:
    if args.duration is not None and args.duration <= 0.0:
        parser.error("--duration must be positive")
    if not str(args.campaign_id).strip():
        parser.error("--campaign-id must not be empty")
    if args.real_hardware:
        if not args.supervised:
            parser.error("real hardware recording requires --supervised")
        if args.isolation_method == "fake":
            parser.error("real hardware requires a physical isolation method")
        for name in (
            "hardware_id",
            "lower_firmware_id",
            "software_baseline",
            "operator",
        ):
            value = str(getattr(args, name)).strip()
            if not value or value in ("LOCAL_FAKE", "LOCAL_TEST", "NOT_RECORDED"):
                parser.error(f"--{name.replace('_', '-')} must identify the real campaign")
    elif args.isolation_method != "fake":
        parser.error("non-hardware recording must use isolation method fake")


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    validate_args(args, parser)
    metadata = {
        "campaign_id": args.campaign_id,
        "real_hardware": args.real_hardware,
        "real_motion": False,
        "supervised": args.supervised,
        "isolation_method": args.isolation_method,
        "hardware_id": args.hardware_id,
        "lower_firmware_id": args.lower_firmware_id,
        "software_baseline": args.software_baseline,
        "operator": args.operator,
    }
    rclpy.init()
    node = Recorder(metadata, args.duration)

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
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
