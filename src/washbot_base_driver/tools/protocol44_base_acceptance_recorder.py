#!/usr/bin/env python3
"""Record a bounded, read-only Protocol 4.4 base acceptance session."""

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
from geometry_msgs.msg import Twist
from rclpy.node import Node
from washbot_msgs.msg import BaseLinkState, BaseState, MotionInhibit


RECORD_SCHEMA = "washbot.protocol44.step44-base-record.v1"
RESULT_REQUIRES_REVIEW = "SUPERVISED_RECORD_REQUIRES_REVIEW"
COMMAND_TOPICS = {
    "controlled_input": "/protocol44/base_acceptance/teleop",
    "selected": "/cmd_vel_selected",
    "collision_safe": "/cmd_vel_collision_safe",
    "final": "/cmd_vel_final",
}
MAX_TRANSITIONS = 10000


def sha256_file(path: pathlib.Path) -> str:
    """Return a streaming SHA-256 digest."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def content_hash(report: Dict[str, object]) -> str:
    """Hash report content independently from JSON whitespace."""
    payload = dict(report)
    payload.pop("content_sha256", None)
    encoded = json.dumps(
        payload, sort_keys=True, separators=(",", ":")
    ).encode()
    return hashlib.sha256(encoded).hexdigest()


def finite(value: float) -> float:
    """Keep non-finite ROS values out of the evidence JSON."""
    return float(value) if math.isfinite(value) else 0.0


class Recorder(Node):
    """Observe the acceptance graph without publishing or calling services."""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("protocol44_base_acceptance_recorder")
        self.args = args
        self.started_monotonic = time.monotonic()
        self.started_unix_s = time.time()
        self.command_metrics = {
            name: {
                "topic": topic,
                "samples": 0,
                "nonzero_samples": 0,
                "max_abs_linear_x": 0.0,
                "max_abs_angular_z": 0.0,
            }
            for name, topic in COMMAND_TOPICS.items()
        }
        self.base_samples = 0
        self.nonzero_actual_velocity_samples = 0
        self.max_abs_actual_vx_m_s = 0.0
        self.max_abs_actual_wz_rad_s = 0.0
        self.boot_ids = set()
        self.session_ids = set()
        self.link_transitions: List[Dict[str, object]] = []
        self.inhibit_transitions: List[Dict[str, object]] = []
        self.diagnostic_changes: List[Dict[str, object]] = []
        self.dropped_transition_records = 0
        self._last_link: Optional[Tuple[object, ...]] = None
        self._last_inhibit: Optional[Tuple[object, ...]] = None
        self._last_diagnostics: Dict[str, Tuple[int, str]] = {}
        for name, topic in COMMAND_TOPICS.items():
            self.create_subscription(
                Twist,
                topic,
                lambda message, key=name: self.on_command(key, message),
                100,
            )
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
        self.create_timer(60.0, self.write_checkpoint)

    def elapsed(self) -> float:
        """Return monotonic campaign age."""
        return time.monotonic() - self.started_monotonic

    def append_transition(
        self, target: List[Dict[str, object]], value: Dict[str, object]
    ) -> None:
        """Bound evidence memory during multi-hour soak runs."""
        if len(target) < MAX_TRANSITIONS:
            target.append(value)
        else:
            self.dropped_transition_records += 1

    def on_command(self, name: str, message: Twist) -> None:
        """Count each stage without forwarding it."""
        metrics = self.command_metrics[name]
        linear_x = finite(message.linear.x)
        angular_z = finite(message.angular.z)
        metrics["samples"] += 1
        metrics["max_abs_linear_x"] = max(
            metrics["max_abs_linear_x"], abs(linear_x)
        )
        metrics["max_abs_angular_z"] = max(
            metrics["max_abs_angular_z"], abs(angular_z)
        )
        if abs(linear_x) > 1e-6 or abs(angular_z) > 1e-6:
            metrics["nonzero_samples"] += 1

    def on_base(self, message: BaseState) -> None:
        """Track actual motion and base identity across restarts."""
        self.base_samples += 1
        actual_vx = int(message.vx_actual_mm_s) / 1000.0
        actual_wz = int(message.wz_actual_mrad_s) / 1000.0
        self.max_abs_actual_vx_m_s = max(
            self.max_abs_actual_vx_m_s, abs(actual_vx)
        )
        self.max_abs_actual_wz_rad_s = max(
            self.max_abs_actual_wz_rad_s, abs(actual_wz)
        )
        if abs(actual_vx) > 0.001 or abs(actual_wz) > 0.001:
            self.nonzero_actual_velocity_samples += 1
        self.boot_ids.add(int(message.boot_id))
        self.session_ids.add(int(message.session_id_echo))

    def on_link(self, message: BaseLinkState) -> None:
        """Preserve link/session edges rather than every 50 Hz sample."""
        key = (
            int(message.state),
            bool(message.motion_allowed),
            bool(message.upper_layer_inhibit),
            int(message.boot_id),
            int(message.session_id),
            str(message.reason),
        )
        if key == self._last_link:
            return
        self._last_link = key
        self.append_transition(
            self.link_transitions,
            {
                "t": self.elapsed(),
                "state": key[0],
                "motion_allowed": key[1],
                "upper_layer_inhibit": key[2],
                "boot_id": key[3],
                "session_id": key[4],
                "reason": key[5],
            },
        )

    def on_inhibit(self, message: MotionInhibit) -> None:
        """Preserve effective gate and policy edges."""
        key = (
            bool(message.inhibited),
            bool(message.allowed),
            int(message.reason_code),
            str(message.reason),
            bool(message.output_enabled),
            bool(message.rearm_required),
        )
        if key == self._last_inhibit:
            return
        self._last_inhibit = key
        self.append_transition(
            self.inhibit_transitions,
            {
                "t": self.elapsed(),
                "inhibited": key[0],
                "allowed": key[1],
                "reason_code": key[2],
                "reason": key[3],
                "output_enabled": key[4],
                "rearm_required": key[5],
            },
        )

    def on_diagnostics(self, message: DiagnosticArray) -> None:
        """Store only diagnostic changes for bounded long-run evidence."""
        for status in message.status:
            key = (int(status.level), str(status.message))
            if self._last_diagnostics.get(status.name) == key:
                continue
            self._last_diagnostics[status.name] = key
            self.append_transition(
                self.diagnostic_changes,
                {
                    "t": self.elapsed(),
                    "name": str(status.name),
                    "level": key[0],
                    "message": key[1],
                },
            )

    def build_report(self) -> Dict[str, object]:
        """Build a review-required snapshot of the observed campaign."""
        prerequisite_acceptance = {}
        for name in ("step41", "step42", "step43"):
            path = pathlib.Path(getattr(self.args, f"{name}_acceptance"))
            prerequisite_acceptance[name] = {
                "path": str(path),
                "sha256": sha256_file(path),
            }
        report: Dict[str, object] = {
            "schema": RECORD_SCHEMA,
            "result": RESULT_REQUIRES_REVIEW,
            "protocol44_base_link_accepted": False,
            "acceptance_pass_is_never_inferred_automatically": True,
            "read_only_recorder": True,
            "publishes_velocity": False,
            "calls_services": False,
            "metadata": {
                "campaign_id": self.args.campaign_id,
                "real_hardware": self.args.real_hardware,
                "real_motion": self.args.real_motion,
                "supervised": self.args.supervised,
                "acceptance_phase": self.args.acceptance_phase,
                "hardware_id": self.args.hardware_id,
                "lower_firmware_id": self.args.lower_firmware_id,
                "software_baseline": self.args.software_baseline,
                "operator": self.args.operator,
                "started_unix_s": self.started_unix_s,
                "ended_unix_s": time.time(),
                "duration_s": self.elapsed(),
            },
            "prerequisite_acceptance": prerequisite_acceptance,
            "command_metrics": self.command_metrics,
            "base_metrics": {
                "samples": self.base_samples,
                "nonzero_actual_velocity_samples": (
                    self.nonzero_actual_velocity_samples
                ),
                "max_abs_actual_vx_m_s": self.max_abs_actual_vx_m_s,
                "max_abs_actual_wz_rad_s": self.max_abs_actual_wz_rad_s,
                "boot_ids": sorted(self.boot_ids),
                "session_ids": sorted(self.session_ids),
            },
            "link_transitions": self.link_transitions,
            "inhibit_transitions": self.inhibit_transitions,
            "diagnostic_changes": self.diagnostic_changes,
            "dropped_transition_records": self.dropped_transition_records,
            "deployment_locks": {
                "final_motion_chain_ready": False,
                "nav2_autostart": False,
            },
        }
        report["content_sha256"] = content_hash(report)
        return report

    def write_checkpoint(self) -> None:
        """Atomically preserve evidence during a long acceptance run."""
        report = self.build_report()
        rendered = json.dumps(report, indent=2, sort_keys=True) + "\n"
        output = pathlib.Path(self.args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        temporary = output.with_suffix(output.suffix + ".tmp")
        temporary.write_text(rendered, encoding="utf-8")
        temporary.replace(output)


def build_parser() -> argparse.ArgumentParser:
    """Create the explicit real-campaign recorder CLI."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--real-motion", action="store_true")
    parser.add_argument("--supervised", action="store_true")
    parser.add_argument("--acceptance-phase", required=True)
    parser.add_argument("--campaign-id", required=True)
    parser.add_argument("--hardware-id", required=True)
    parser.add_argument("--lower-firmware-id", required=True)
    parser.add_argument("--software-baseline", required=True)
    parser.add_argument("--operator", required=True)
    parser.add_argument("--step41-acceptance", required=True)
    parser.add_argument("--step42-acceptance", required=True)
    parser.add_argument("--step43-acceptance", required=True)
    return parser


def validate_args(
    args: argparse.Namespace, parser: argparse.ArgumentParser
) -> None:
    """Reject non-real or unidentified recording attempts."""
    if not args.real_hardware or not args.real_motion or not args.supervised:
        parser.error(
            "base acceptance recording requires real supervised motion"
        )
    output = pathlib.Path(args.output).expanduser()
    if not output.is_absolute():
        parser.error("--output must be absolute")
    for name in (
        "campaign_id",
        "hardware_id",
        "lower_firmware_id",
        "software_baseline",
        "operator",
    ):
        value = str(getattr(args, name)).strip()
        if not value or value.startswith("NOT_"):
            parser.error(f"--{name.replace('_', '-')} must be recorded")
    for name in (
        "step41_acceptance",
        "step42_acceptance",
        "step43_acceptance",
    ):
        path = pathlib.Path(getattr(args, name)).expanduser()
        if not path.is_absolute() or not path.is_file():
            parser.error(
                f"--{name.replace('_', '-')} must be an absolute file"
            )


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run until interrupted and always write the last checkpoint."""
    parser = build_parser()
    args = parser.parse_args(argv)
    validate_args(args, parser)
    rclpy.init(args=None)
    node = Recorder(args)

    def stop(_signum, _frame):
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        rclpy.spin(node)
    finally:
        node.write_checkpoint()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
