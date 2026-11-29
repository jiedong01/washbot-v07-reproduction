#!/usr/bin/env python3
"""Protocol 4.3 zero-motion ultrasonic acceptance collector."""

import argparse
import datetime
import json
import math
import pathlib
import re
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range
from washbot_msgs.msg import BaseState, UltrasonicState


FORMAL_ACCEPTANCE_MINIMUM_SAMPLES = 1000
DIAGNOSTIC_ERROR_KEYS = (
    "tx_failures",
    "parser_crc_errors",
    "parser_version_errors",
    "parser_length_errors",
    "invalid_datagrams",
    "invalid_payloads",
)

PROTOCOL5_BASE_STATE_MINIMUM_RATE_HZ = 45.0


def uint8_value(value):
    if isinstance(value, (bytes, bytearray)):
        return value[0]
    return int(value)


def git_commit_sha(value):
    normalized = value.strip().lower()
    if not re.fullmatch(r"(?:[0-9a-f]{40}|[0-9a-f]{64})", normalized):
        raise argparse.ArgumentTypeError("Git SHA must contain 40 or 64 hex digits")
    return normalized


def validate_evidence_contract(parser, args):
    if args.duration <= 0.0:
        parser.error("--duration must be positive")
    if args.minimum_samples <= 0:
        parser.error("--minimum-samples must be positive")
    if args.evidence_class != "protocol43a_full_acceptance":
        return
    if args.minimum_samples < FORMAL_ACCEPTANCE_MINIMUM_SAMPLES:
        parser.error("formal Protocol 4.3-A acceptance requires at least 1000 samples")
    if args.software_git_sha is None:
        parser.error("formal Protocol 4.3-A acceptance requires --software-git-sha")
    if args.software_worktree_dirty is None:
        parser.error(
            "formal Protocol 4.3-A acceptance requires --software-worktree-dirty"
        )


def evidence_identity(args):
    dirty = args.software_worktree_dirty
    return {
        "schema": "washbot.protocol43.zero_motion.v1",
        "evidence_class": args.evidence_class,
        "generated_at_utc": datetime.datetime.now(
            datetime.timezone.utc
        ).isoformat(),
        "software_git_sha": args.software_git_sha,
        "software_worktree_dirty": (
            None if dirty is None else dirty == "true"
        ),
        "protocol_version": getattr(args, "protocol_version", "4.3"),
    }


class Collector(Node):
    def __init__(self, protocol_version="4.3"):
        super().__init__("protocol43_ultrasonic_check")
        self.protocol_diagnostic_name = (
            "washbot_base_driver/protocol5/communication"
            if protocol_version == "5.0"
            else f"washbot_base_driver/protocol{protocol_version}"
        )
        self.started = time.monotonic()
        self.base = []
        self.odom = []
        self.ultrasonic = []
        self.ranges = [[] for _ in range(4)]
        self.scan = []
        self.filtered_odom = []
        self.maps = []
        self.diagnostics = {}
        self.diagnostic_samples = []
        self.create_subscription(BaseState, "/base/state", self.on_base, 50)
        self.create_subscription(Odometry, "/wheel/odom", self.on_odom, 50)
        self.create_subscription(
            UltrasonicState,
            "/base/ultrasonic_state",
            self.on_ultrasonic,
            50,
        )
        self.create_subscription(
            DiagnosticArray, "/diagnostics", self.on_diagnostics, 20
        )
        for index in range(4):
            self.create_subscription(
                Range,
                f"/ultrasonic/us{index}",
                lambda message, sensor=index: self.on_range(sensor, message),
                20,
            )
        self.create_subscription(LaserScan, "/scan", self.on_scan, 20)
        self.create_subscription(
            Odometry, "/odom", self.on_filtered_odom, 50
        )
        self.create_subscription(OccupancyGrid, "/map", self.on_map, 10)

    def elapsed(self):
        return time.monotonic() - self.started

    def on_base(self, message):
        self.base.append(
            {
                "t": self.elapsed(),
                "seq": int(message.frame_seq),
                "safety_state": uint8_value(message.safety_state),
                "status_flags": int(message.status_flags),
                "session_id_echo": int(message.session_id_echo),
                "cmd_seq_echo": int(message.cmd_seq_echo),
                "vx_command_mm_s": int(message.vx_command_mm_s),
                "wz_command_mrad_s": int(message.wz_command_mrad_s),
                "vx_applied_mm_s": int(message.vx_applied_mm_s),
                "wz_applied_mrad_s": int(message.wz_applied_mrad_s),
                "vx_actual_mm_s": int(message.vx_actual_mm_s),
                "wz_actual_mrad_s": int(message.wz_actual_mrad_s),
                "left_velocity_mm_s": int(message.left_velocity_mm_s),
                "right_velocity_mm_s": int(message.right_velocity_mm_s),
            }
        )

    def on_odom(self, _message):
        self.odom.append(self.elapsed())

    def on_ultrasonic(self, message):
        self.ultrasonic.append(
            {
                "t": self.elapsed(),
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
            }
        )

    def on_range(self, index, message):
        self.ranges[index].append(
            {
                "t": self.elapsed(),
                "frame_id": message.header.frame_id,
                "header_stamp_ns": (
                    int(message.header.stamp.sec) * 1_000_000_000
                    + int(message.header.stamp.nanosec)
                ),
                "range": float(message.range),
                "radiation_type": uint8_value(message.radiation_type),
                "field_of_view": float(message.field_of_view),
                "min_range": float(message.min_range),
                "max_range": float(message.max_range),
            }
        )

    def on_scan(self, message):
        self.scan.append(
            {
                "t": self.elapsed(),
                "frame_id": str(message.header.frame_id),
                "stamp_ns": (
                    int(message.header.stamp.sec) * 1_000_000_000
                    + int(message.header.stamp.nanosec)
                ),
                "finite_ranges": sum(
                    math.isfinite(value) for value in message.ranges
                ),
            }
        )

    def on_filtered_odom(self, message):
        self.filtered_odom.append(
            {
                "t": self.elapsed(),
                "frame_id": str(message.header.frame_id),
                "child_frame_id": str(message.child_frame_id),
                "stamp_ns": (
                    int(message.header.stamp.sec) * 1_000_000_000
                    + int(message.header.stamp.nanosec)
                ),
            }
        )

    def on_map(self, message):
        self.maps.append(
            {
                "t": self.elapsed(),
                "frame_id": str(message.header.frame_id),
                "stamp_ns": (
                    int(message.header.stamp.sec) * 1_000_000_000
                    + int(message.header.stamp.nanosec)
                ),
                "width": int(message.info.width),
                "height": int(message.info.height),
                "resolution": float(message.info.resolution),
            }
        )

    def on_diagnostics(self, message):
        for status in message.status:
            if status.name == self.protocol_diagnostic_name:
                self.diagnostics = {item.key: item.value for item in status.values}
                self.diagnostics["_level"] = uint8_value(status.level)
                self.diagnostics["_message"] = status.message
                self.diagnostic_samples.append(
                    {"t": self.elapsed(), **self.diagnostics}
                )


def frequency(samples, key="t"):
    if len(samples) < 2:
        return 0.0
    first = samples[0][key] if isinstance(samples[0], dict) else samples[0]
    last = samples[-1][key] if isinstance(samples[-1], dict) else samples[-1]
    return (len(samples) - 1) / (last - first) if last > first else 0.0


def numeric_statistics(values):
    if not values:
        return {
            "count": 0,
            "minimum": None,
            "maximum": None,
            "mean": None,
            "standard_deviation": None,
            "peak_to_peak": None,
        }
    mean = sum(values) / len(values)
    variance = sum((value - mean) ** 2 for value in values) / len(values)
    minimum = min(values)
    maximum = max(values)
    return {
        "count": len(values),
        "minimum": minimum,
        "maximum": maximum,
        "mean": mean,
        "standard_deviation": math.sqrt(variance),
        "peak_to_peak": maximum - minimum,
    }


def timing_statistics(samples, key="t"):
    times = [
        sample[key] if isinstance(sample, dict) else sample
        for sample in samples
    ]
    intervals = [
        current - previous
        for previous, current in zip(times, times[1:])
        if current >= previous
    ]
    return {
        "sample_count": len(samples),
        "frequency_hz": frequency(samples, key),
        "period_s": numeric_statistics(intervals),
    }


def sequence_statistics(samples):
    missing = 0
    duplicates = 0
    old_or_out_of_order = 0
    wraps = 0
    for previous, current in zip(samples, samples[1:]):
        previous_seq = previous["seq"]
        current_seq = current["seq"]
        delta = (current_seq - previous_seq) & 0xFFFF
        if delta == 0:
            duplicates += 1
        elif delta < 0x8000:
            missing += delta - 1
            if current_seq < previous_seq:
                wraps += 1
        else:
            old_or_out_of_order += 1
    return {
        "inferred_missing_frames": missing,
        "duplicate_frames": duplicates,
        "old_or_out_of_order_frames": old_or_out_of_order,
        "sequence_wraps": wraps,
    }


def count_transitions(samples, key):
    return sum(
        previous[key] != current[key]
        for previous, current in zip(samples, samples[1:])
    )


def value_histogram(samples, key):
    counts = {}
    for sample in samples:
        value = f"0x{sample[key]:02X}"
        counts[value] = counts.get(value, 0) + 1
    return counts


def base_state_statistics(samples):
    velocity_keys = (
        "vx_command_mm_s",
        "wz_command_mrad_s",
        "vx_applied_mm_s",
        "wz_applied_mrad_s",
        "vx_actual_mm_s",
        "wz_actual_mrad_s",
        "left_velocity_mm_s",
        "right_velocity_mm_s",
    )
    return {
        **timing_statistics(samples),
        **sequence_statistics(samples),
        "nonzero_velocity_samples": sum(
            any(sample[key] != 0 for key in velocity_keys)
            for sample in samples
        ),
        "maximum_absolute_velocity_fields": {
            key: max((abs(sample[key]) for sample in samples), default=0)
            for key in velocity_keys
        },
        "estop_samples": sum(
            sample["safety_state"] == BaseState.SAFETY_ESTOP
            or sample["status_flags"] & BaseState.STATUS_ESTOP_ACTIVE
            for sample in samples
        ),
        "driver_fault_samples": sum(
            sample["status_flags"]
            & (
                BaseState.STATUS_LEFT_DRIVER_FAULT
                | BaseState.STATUS_RIGHT_DRIVER_FAULT
            )
            != 0
            for sample in samples
        ),
        "encoder_fault_samples": sum(
            sample["status_flags"]
            & (
                BaseState.STATUS_LEFT_ENCODER_FAULT
                | BaseState.STATUS_RIGHT_ENCODER_FAULT
            )
            != 0
            for sample in samples
        ),
        "ultrasonic_stale_samples": sum(
            sample["status_flags"] & BaseState.STATUS_ULTRASONIC_STALE != 0
            for sample in samples
        ),
    }


def ultrasonic_statistics(samples):
    mask_keys = (
        "valid_mask",
        "fault_mask",
        "active_mask",
        "stop_mask",
        "warning_mask",
        "hard_stop_mask",
    )
    channels = []
    for index in range(4):
        valid_values = [
            sample["distance_mm"][index]
            for sample in samples
            if sample["valid_mask"] & (1 << index)
            and sample["distance_mm"][index] != UltrasonicState.INVALID_DISTANCE
        ]
        channels.append(
            {
                "channel": index,
                "valid_bit_samples": sum(
                    sample["valid_mask"] & (1 << index) != 0
                    for sample in samples
                ),
                "fault_bit_samples": sum(
                    sample["fault_mask"] & (1 << index) != 0
                    for sample in samples
                ),
                "invalid_ffff_samples": sum(
                    sample["distance_mm"][index]
                    == UltrasonicState.INVALID_DISTANCE
                    for sample in samples
                ),
                "zero_distance_samples": sum(
                    sample["distance_mm"][index] == 0
                    for sample in samples
                ),
                "unique_valid_values": len(set(valid_values)),
                "valid_distance_mm": numeric_statistics(valid_values),
            }
        )
    semantic_invalid_samples = sum(
        sample["fault_mask"] != ((~sample["valid_mask"]) & 0x0F)
        or any(
            bool(sample["valid_mask"] & (1 << index))
            == (
                sample["distance_mm"][index]
                == UltrasonicState.INVALID_DISTANCE
            )
            for index in range(4)
        )
        for sample in samples
    )
    return {
        **timing_statistics(samples),
        **sequence_statistics(samples),
        "stamp_ms": numeric_statistics(
            [sample["stamp_ms"] for sample in samples]
        ),
        "mask_changes": {
            key: count_transitions(samples, key) for key in mask_keys
        },
        "mask_histograms": {
            key: value_histogram(samples, key) for key in mask_keys
        },
        "semantic_invalid_samples": semantic_invalid_samples,
        "stop_mask_nonzero_samples": sum(
            sample["stop_mask"] != 0 for sample in samples
        ),
        "channels": channels,
    }


def range_statistics(samples):
    finite_ranges = [
        sample["range"] for sample in samples if math.isfinite(sample["range"])
    ]
    return {
        **timing_statistics(samples),
        "finite_range": numeric_statistics(finite_ranges),
        "nonfinite_samples": len(samples) - len(finite_ranges),
        "nonzero_header_stamp_samples": sum(
            sample["header_stamp_ns"] > 0 for sample in samples
        ),
        "frame_ids": sorted({sample["frame_id"] for sample in samples}),
        "radiation_types": sorted(
            {sample["radiation_type"] for sample in samples}
        ),
        "field_of_view_values": sorted(
            {sample["field_of_view"] for sample in samples}
        ),
        "min_range_values": sorted(
            {sample["min_range"] for sample in samples}
        ),
        "max_range_values": sorted(
            {sample["max_range"] for sample in samples}
        ),
    }


def json_safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, list):
        return [json_safe(item) for item in value]
    return value


def diagnostic_counter_statistics(samples):
    """Summarize cumulative driver counters within this observation window."""
    result = {}
    for key in DIAGNOSTIC_ERROR_KEYS:
        values = []
        for sample in samples:
            try:
                values.append(int(sample[key]))
            except (KeyError, TypeError, ValueError):
                continue
        increase = sum(
            max(0, current - previous)
            for previous, current in zip(values, values[1:])
        )
        result[key] = {
            "first": values[0] if values else None,
            "last": values[-1] if values else None,
            "increase": increase,
        }
    return result


def evaluate(
    node,
    expected_frames,
    minimum_samples,
    profile="base",
    minimum_scan_samples=5,
    minimum_filtered_odom_samples=20,
    minimum_map_samples=1,
    protocol_version="4.3",
):
    failures = []
    if len(node.base) < minimum_samples:
        failures.append("BASE_STATE samples below minimum")
    if (
        protocol_version == "5.0"
        and frequency(node.base) < PROTOCOL5_BASE_STATE_MINIMUM_RATE_HZ
    ):
        failures.append(
            "BASE_STATE rate below Protocol 5 minimum: "
            f"{frequency(node.base):.3f}Hz < "
            f"{PROTOCOL5_BASE_STATE_MINIMUM_RATE_HZ:.1f}Hz"
        )
    if protocol_version != "5.0" and len(node.odom) < minimum_samples:
        failures.append("/wheel/odom samples below minimum")
    if len(node.ultrasonic) < minimum_samples:
        failures.append("ULTRASONIC_STATE samples below minimum")
    for sample in node.ultrasonic:
        if sample["valid_mask"] != 0x0F or sample["fault_mask"] != 0:
            failures.append("four-channel valid/fault masks are not healthy")
            break
        if sample["warning_mask"] != 0 or sample["hard_stop_mask"] != 0:
            failures.append("4.4 warning/hard-stop fields are active")
            break
        if sample["stop_mask"] != 0 or sample["safety_state"] != 0:
            failures.append("obstacle stop is active")
            break
        if any(value == 0xFFFF for value in sample["distance_mm"]):
            failures.append("valid channel contains 0xFFFF")
            break
    for index, samples in enumerate(node.ranges):
        if len(samples) < minimum_samples:
            failures.append(f"/ultrasonic/us{index} samples below minimum")
            continue
        if any(sample["frame_id"] != expected_frames[index] for sample in samples):
            failures.append(f"/ultrasonic/us{index} frame_id mismatch")
        if any(sample["header_stamp_ns"] <= 0 for sample in samples):
            failures.append(f"/ultrasonic/us{index} header stamp is invalid")
        if any(not math.isfinite(sample["range"]) for sample in samples):
            failures.append(f"/ultrasonic/us{index} has invalid Range data")
        if any(sample["radiation_type"] != Range.ULTRASOUND for sample in samples):
            failures.append(f"/ultrasonic/us{index} radiation_type mismatch")
        if any(
            sample["field_of_view"] <= 0.0
            or sample["min_range"] < 0.0
            or sample["max_range"] <= sample["min_range"]
            for sample in samples
        ):
            failures.append(f"/ultrasonic/us{index} Range metadata is invalid")
    if any(
        sample[key] != 0
        for sample in node.base
        for key in (
            "vx_command_mm_s",
            "wz_command_mrad_s",
            "vx_applied_mm_s",
            "wz_applied_mrad_s",
            "vx_actual_mm_s",
            "wz_actual_mrad_s",
            "left_velocity_mm_s",
            "right_velocity_mm_s",
        )
    ):
        failures.append("BASE_STATE reports nonzero velocity in zero-motion mode")
    if any(
        sample["safety_state"] == BaseState.SAFETY_ESTOP
        or sample["status_flags"] & BaseState.STATUS_ESTOP_ACTIVE
        for sample in node.base
    ):
        failures.append("BASE_STATE reports ESTOP")
    blocking_status_mask = (
        BaseState.STATUS_COMM_HARD_TIMEOUT
        | BaseState.STATUS_LEFT_ENCODER_FAULT
        | BaseState.STATUS_RIGHT_ENCODER_FAULT
        | BaseState.STATUS_LEFT_DRIVER_FAULT
        | BaseState.STATUS_RIGHT_DRIVER_FAULT
        | BaseState.STATUS_ULTRASONIC_STALE
    )
    if any(sample["status_flags"] & blocking_status_mask for sample in node.base):
        failures.append("BASE_STATE reports communication/driver/encoder/ultrasonic fault")
    diagnostics = node.diagnostics
    if diagnostics.get("_level") != 0:
        failures.append(
            f"driver diagnostic level={diagnostics.get('_level')!r}: "
            f"{diagnostics.get('_message', '')}"
        )
    expected_diagnostics = [
        ("protocol_version", protocol_version),
        ("ultrasonic_readiness_required", "true"),
        ("ultrasonic_ready", "true"),
        ("session_ready", "true"),
        ("fault_latched", "false"),
    ]
    if protocol_version != "5.0":
        expected_diagnostics.extend(
            (("motion_allowed", "true"), ("odometry_state", "VALID"))
        )
    for key, expected in expected_diagnostics:
        if diagnostics.get(key) != expected:
            failures.append(f"diagnostic {key}={diagnostics.get(key)!r}, expected {expected!r}")
    if protocol_version == "5.0":
        try:
            inhibit_reasons = int(
                diagnostics.get("protocol5_motion_inhibit_reasons", ""), 0
            )
        except (TypeError, ValueError):
            failures.append("diagnostic protocol5_motion_inhibit_reasons is invalid")
        else:
            if inhibit_reasons & ~0x02:
                failures.append(
                    "Protocol 5 has non-rearm motion inhibits: "
                    f"0x{inhibit_reasons:08X}"
                )
        if diagnostics.get("mode_transition_pending") != "false":
            failures.append("Protocol 5 mode transition is still pending")
    diagnostic_samples = getattr(
        node,
        "diagnostic_samples",
        [diagnostics] if diagnostics else [],
    )
    counter_statistics = diagnostic_counter_statistics(diagnostic_samples)
    for key, statistics in counter_statistics.items():
        if statistics["increase"] > 0:
            failures.append(
                f"diagnostic {key} increased during observation"
            )
    if profile in ("joint", "ekf", "mapping", "localization"):
        if len(node.scan) < minimum_scan_samples:
            failures.append("/scan samples below minimum")
        elif any(
            sample["frame_id"] != "rplidar_link"
            or sample["stamp_ns"] <= 0
            or sample["finite_ranges"] <= 0
            for sample in node.scan
        ):
            failures.append("/scan frame/stamp/range data is invalid")
    if profile in ("ekf", "mapping", "localization"):
        if len(node.filtered_odom) < minimum_filtered_odom_samples:
            failures.append("/odom samples below minimum")
        elif any(
            sample["frame_id"] != "odom"
            or sample["child_frame_id"] != "base_footprint"
            or sample["stamp_ns"] <= 0
            for sample in node.filtered_odom
        ):
            failures.append("/odom frame or stamp is invalid")
    if profile in ("mapping", "localization"):
        if len(node.maps) < minimum_map_samples:
            failures.append("/map samples below minimum")
        elif any(
            sample["frame_id"] != "map"
            or sample["width"] <= 0
            or sample["height"] <= 0
            or sample["resolution"] <= 0.0
            for sample in node.maps
        ):
            failures.append("/map metadata is invalid")
    return failures


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--minimum-samples", type=int, default=80)
    parser.add_argument(
        "--protocol-version", choices=("4.3", "5.0"), default="4.3"
    )
    parser.add_argument(
        "--profile",
        choices=("base", "joint", "ekf", "mapping", "localization"),
        default="base",
    )
    parser.add_argument("--minimum-scan-samples", type=int, default=5)
    parser.add_argument(
        "--minimum-filtered-odom-samples", type=int, default=20
    )
    parser.add_argument("--minimum-map-samples", type=int, default=1)
    parser.add_argument("--output", required=True)
    parser.add_argument(
        "--evidence-class",
        choices=(
            "generic",
            "protocol43a_full_acceptance",
            "protocol43b_short_gate",
        ),
        default="generic",
    )
    parser.add_argument("--software-git-sha", type=git_commit_sha)
    parser.add_argument(
        "--software-worktree-dirty",
        choices=("true", "false"),
    )
    parser.add_argument(
        "--expected-frames",
        nargs=4,
        default=[f"ultrasonic_us{index}" for index in range(4)],
    )
    args = parser.parse_args()
    validate_evidence_contract(parser, args)

    rclpy.init()
    node = Collector(args.protocol_version)
    deadline = time.monotonic() + args.duration
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        failures = evaluate(
            node,
            args.expected_frames,
            args.minimum_samples,
            args.profile,
            args.minimum_scan_samples,
            args.minimum_filtered_odom_samples,
            args.minimum_map_samples,
            args.protocol_version,
        )
        evidence = {
            **evidence_identity(args),
            "result": "PASS" if not failures else "FAIL",
            "failures": failures,
            "duration_s": args.duration,
            "minimum_samples": args.minimum_samples,
            "profile": args.profile,
            "base_state_samples": len(node.base),
            "base_state_rate_hz": frequency(node.base),
            "base_state_statistics": base_state_statistics(node.base),
            "wheel_odom_samples": len(node.odom),
            "wheel_odom_rate_hz": frequency(node.odom),
            "ultrasonic_state_samples": len(node.ultrasonic),
            "ultrasonic_state_rate_hz": frequency(node.ultrasonic),
            "ultrasonic_statistics": ultrasonic_statistics(node.ultrasonic),
            "range_rates_hz": [frequency(samples) for samples in node.ranges],
            "range_statistics": [
                range_statistics(samples) for samples in node.ranges
            ],
            "latest_base_state": node.base[-1] if node.base else None,
            "latest_ultrasonic": node.ultrasonic[-1] if node.ultrasonic else None,
            "latest_ranges": [samples[-1] if samples else None for samples in node.ranges],
            "diagnostics": node.diagnostics,
            "diagnostic_counter_statistics": diagnostic_counter_statistics(
                node.diagnostic_samples
            ),
            "scan_samples": len(node.scan),
            "scan_rate_hz": frequency(node.scan),
            "filtered_odom_samples": len(node.filtered_odom),
            "filtered_odom_rate_hz": frequency(node.filtered_odom),
            "map_samples": len(node.maps),
            "latest_scan": node.scan[-1] if node.scan else None,
            "latest_filtered_odom": (
                node.filtered_odom[-1] if node.filtered_odom else None
            ),
            "latest_map": node.maps[-1] if node.maps else None,
        }
        json_evidence = json_safe(evidence)
        path = pathlib.Path(args.output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            json.dumps(
                json_evidence,
                ensure_ascii=False,
                indent=2,
                allow_nan=False,
            )
            + "\n",
            encoding="utf-8",
        )
        print(
            json.dumps(
                json_evidence,
                ensure_ascii=False,
                indent=2,
                allow_nan=False,
            )
        )
        return 0 if not failures else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
