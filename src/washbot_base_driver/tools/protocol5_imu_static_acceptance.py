#!/usr/bin/env python3
"""Read-only Protocol 5 IMU static acceptance collector (v2).

Adds stationary bias/noise thresholds and calib_state / validity checks via
/diagnostics. Host default IMU covariances remain unknown (-1) until a later
measured-covariance step; validity is enforced from MCU status bits, not from
covariance[0] != -1.
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import os
import pathlib
import statistics
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple


STANDARD_GRAVITY_M_S2 = 9.80665
IMU_STATUS_ACCEL_VALID = 1 << 0
IMU_STATUS_GYRO_VALID = 1 << 1
IMU_STATUS_TILT_VALID = 1 << 2
IMU_STATUS_YAW_VALID = 1 << 3
IMU_STATUS_SATURATED = 1 << 4
IMU_STATUS_SENSOR_FAULT = 1 << 5
IMU_STATUS_VALID_MASK = (
    IMU_STATUS_ACCEL_VALID
    | IMU_STATUS_GYRO_VALID
    | IMU_STATUS_TILT_VALID
    | IMU_STATUS_YAW_VALID
)
IMU_CALIB_STATE_CALIBRATED = 3


def positive_float(value: str) -> float:
    parsed = float(value)
    if not math.isfinite(parsed) or parsed <= 0.0:
        raise argparse.ArgumentTypeError("must be a positive finite number")
    return parsed


def positive_int(value: str) -> int:
    parsed = int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return parsed


def finite_values(samples: Sequence[dict], key: str) -> List[float]:
    return [float(sample[key]) for sample in samples if math.isfinite(sample[key])]


def maximum_or_none(values: Sequence[float]) -> Optional[float]:
    return max(values) if values else None


def mean_or_none(values: Sequence[float]) -> Optional[float]:
    return statistics.fmean(values) if values else None


def stddev_or_none(values: Sequence[float]) -> Optional[float]:
    if len(values) < 2:
        return None
    return statistics.pstdev(values)


def shortest_angle_delta(current: float, previous: float) -> float:
    return math.atan2(math.sin(current - previous), math.cos(current - previous))


def quaternion_yaw(sample: dict) -> float:
    x = sample["orientation_x"]
    y = sample["orientation_y"]
    z = sample["orientation_z"]
    w = sample["orientation_w"]
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(sin_yaw, cos_yaw)


def parse_status_bits(raw: Any) -> Optional[int]:
    if raw is None:
        return None
    text = str(raw).strip()
    if not text or text == "not_available":
        return None
    try:
        return int(text, 0)
    except ValueError:
        return None


def decode_imu_status(status: int) -> List[str]:
    """Decode Protocol 5 IMU_STATE status bits into human-readable labels."""
    labels: List[str] = []
    bit_names = (
        (IMU_STATUS_ACCEL_VALID, "AccelValid"),
        (IMU_STATUS_GYRO_VALID, "GyroValid"),
        (IMU_STATUS_TILT_VALID, "TiltValid"),
        (IMU_STATUS_YAW_VALID, "YawValid"),
        (IMU_STATUS_SATURATED, "Saturated"),
        (IMU_STATUS_SENSOR_FAULT, "SensorFault"),
    )
    for mask, name in bit_names:
        if status & mask:
            labels.append(name)
    if not labels:
        labels.append("none")
    return labels


def parse_nonneg_int(raw: Any) -> Optional[int]:
    if raw is None:
        return None
    text = str(raw).strip()
    if not text or text == "not_available":
        return None
    try:
        return int(text, 0)
    except ValueError:
        return None


def extract_imu_diagnostic(snapshots: Sequence[dict]) -> Optional[dict]:
    """Return the latest IMU diagnostic key/value map from collected snapshots."""
    latest = None
    for snapshot in snapshots:
        for status in snapshot.get("status") or []:
            name = str(status.get("name") or "")
            if "protocol5/imu" not in name and not name.endswith("/imu"):
                continue
            values = {
                str(item.get("key")): str(item.get("value"))
                for item in (status.get("values") or [])
            }
            latest = {
                "name": name,
                "level": status.get("level"),
                "message": status.get("message"),
                "values": values,
                "received_monotonic": snapshot.get("received_monotonic"),
            }
    return latest


def imu_publish_blocked_by_fault(imu_diag: Optional[dict]) -> bool:
    """True when Host is receiving MCU IMU_STATE but refusing to publish ROS."""
    if imu_diag is None:
        return False
    values = imu_diag.get("values") or {}
    status_bits = parse_status_bits(values.get("last_status"))
    published = parse_nonneg_int(values.get("published_frames"))
    fault_frames = parse_nonneg_int(values.get("fault_frames"))
    sensor_fault = (
        status_bits is not None and (status_bits & IMU_STATUS_SENSOR_FAULT) != 0
    )
    if sensor_fault and (published is None or published == 0):
        return True
    if published == 0 and fault_frames is not None and fault_frames > 0:
        return True
    return False


def format_imu_fault_lines(diag_metrics: dict) -> List[str]:
    """Build printable IMU diagnostic / fault explanation lines."""
    lines: List[str] = []
    imu_diag = diag_metrics.get("imu_diagnostic")
    if imu_diag is None:
        lines.append("  imu_diag=<missing>  （无 protocol5/imu 诊断；可能是 DDS/节点未就绪）")
        return lines

    values = imu_diag.get("values") or {}
    status_bits = parse_status_bits(
        diag_metrics.get("last_status_raw") or values.get("last_status")
    )
    status_raw = diag_metrics.get("last_status_raw") or values.get("last_status")
    if status_bits is not None:
        decoded = ",".join(decode_imu_status(status_bits))
        status_text = f"0x{status_bits:02X} ({decoded})"
    else:
        status_text = f"{status_raw or 'not_available'}"

    lines.append(
        f"  imu_diag message={imu_diag.get('message')!r} level={imu_diag.get('level')}"
    )
    lines.append(f"  last_status={status_text}")
    lines.append(
        "  published_frames={pub} valid_frames={valid} "
        "fault_frames={fault} invalid_frames={invalid}".format(
            pub=values.get("published_frames", "n/a"),
            valid=values.get("valid_frames", "n/a"),
            fault=values.get("fault_frames", "n/a"),
            invalid=values.get("invalid_frames", "n/a"),
        )
    )
    lines.append(
        "  last_sequence={seq} last_stamp_ms={stamp} "
        "last_valid_age_ms={age}".format(
            seq=values.get("last_sequence", "n/a"),
            stamp=values.get("last_stamp_ms", "n/a"),
            age=values.get("last_valid_age_ms", "n/a"),
        )
    )
    lines.append(
        "  calib_state={calib} calibrated={calibrated}".format(
            calib=diag_metrics.get("last_calib_state", values.get("last_calib_state")),
            calibrated=diag_metrics.get(
                "last_calibrated", values.get("last_calibrated")
            ),
        )
    )

    published = parse_nonneg_int(values.get("published_frames"))
    if (
        status_bits is not None
        and (status_bits & IMU_STATUS_SENSOR_FAULT)
        and (published is None or published == 0)
    ):
        lines.append(
            "  [原因] MCU IMU_STATE 置 SensorFault(bit5)；Host 拒发 /imu/data。"
            "请查 MCU/传感器，不是 DDS 发现超时。"
        )
    elif published == 0 and parse_nonneg_int(values.get("fault_frames")):
        lines.append(
            "  [原因] published_frames=0 且 fault_frames>0；Host 未向 ROS 发布 IMU。"
            "优先查 MCU status/故障计数，不是单纯 DDS。"
        )
    elif published == 0:
        seq = values.get("last_sequence")
        if seq not in (None, "not_available", "n/a", ""):
            lines.append(
                "  [原因] MCU 有 sequence 但 ROS 未发布；核对 status 有效位与桥接门控。"
            )
        else:
            lines.append(
                "  [原因] 无 ROS IMU 样本且诊断无 sequence；再查 DDS/ROS_DOMAIN_ID。"
            )

    stamp = values.get("last_stamp_ms")
    if stamp not in (None, "not_available", "n/a", "") and published == 0:
        lines.append(
            "  [提示] last_stamp_ms 若长时间不变而 last_sequence 仍上涨，"
            "属 MCU 时间戳异常，需下位机排查。"
        )
    return lines


def print_imu_fault_detail(diag_metrics: dict) -> None:
    print("  --- IMU 诊断/故障 ---")
    for line in format_imu_fault_lines(diag_metrics):
        print(line)


def analyze_diagnostics(diag_snapshots: Sequence[dict], args) -> Tuple[dict, dict]:
    imu_diag = extract_imu_diagnostic(diag_snapshots)
    metrics: Dict[str, Any] = {
        "diagnostics_sample_count": len(diag_snapshots),
        "imu_diagnostic": imu_diag,
    }
    if imu_diag is None:
        checks = {
            "diagnostics_imu_present": False,
            "imu_calib_state_calibrated": False,
            "imu_last_calibrated_true": False,
            "imu_status_valid_bits": False,
            "imu_status_not_saturated": False,
            "imu_status_not_fault": False,
        }
        return checks, metrics

    values = imu_diag["values"]
    calib_raw = values.get("last_calib_state")
    try:
        calib_state = int(str(calib_raw).strip()) if calib_raw not in (None, "not_available") else None
    except ValueError:
        calib_state = None
    last_calibrated = str(values.get("last_calibrated", "")).lower() == "true"
    status_bits = parse_status_bits(values.get("last_status"))
    metrics.update(
        {
            "last_calib_state": calib_state,
            "last_calibrated": last_calibrated,
            "last_status": status_bits,
            "last_status_raw": values.get("last_status"),
            "last_saturated": values.get("last_saturated"),
            "published_frames": values.get("published_frames"),
            "valid_frames": values.get("valid_frames"),
            "fault_frames": values.get("fault_frames"),
            "invalid_frames": values.get("invalid_frames"),
            "last_sequence": values.get("last_sequence"),
            "last_stamp_ms": values.get("last_stamp_ms"),
            "last_valid_age_ms": values.get("last_valid_age_ms"),
            "status_bits_decoded": (
                decode_imu_status(status_bits) if status_bits is not None else None
            ),
        }
    )
    checks = {
        "diagnostics_imu_present": True,
        "imu_calib_state_calibrated": calib_state == IMU_CALIB_STATE_CALIBRATED,
        "imu_last_calibrated_true": last_calibrated,
        "imu_status_valid_bits": (
            status_bits is not None
            and (status_bits & IMU_STATUS_VALID_MASK) == IMU_STATUS_VALID_MASK
        ),
        "imu_status_not_saturated": (
            status_bits is not None and (status_bits & IMU_STATUS_SATURATED) == 0
        ),
        "imu_status_not_fault": (
            status_bits is not None and (status_bits & IMU_STATUS_SENSOR_FAULT) == 0
        ),
    }
    if getattr(args, "require_known_covariance", False):
        # Optional later-phase gate; default off because Host leaves [0]=-1 until measured.
        pass
    return checks, metrics


def analyze_covariance_mirror(samples: Sequence[dict], args) -> Tuple[dict, dict]:
    """ROS covariance mirror.

    Protocol/Host leave covariance[0]=-1 as *unknown* until measured. Validity is
    therefore not proven by [0]!=-1. Default check: report values and optionally
    require known covariance when --require-known-covariance is set.
    """
    if not samples:
        checks = {"imu_covariance_mirror": False}
        return checks, {
            "orientation_covariance_0": None,
            "angular_velocity_covariance_0": None,
            "linear_acceleration_covariance_0": None,
        }

    orientation = [sample.get("orientation_covariance_0") for sample in samples]
    angular = [sample.get("angular_velocity_covariance_0") for sample in samples]
    linear = [sample.get("linear_acceleration_covariance_0") for sample in samples]
    metrics = {
        "orientation_covariance_0": mean_or_none(
            [float(value) for value in orientation if value is not None and math.isfinite(value)]
        ),
        "angular_velocity_covariance_0": mean_or_none(
            [float(value) for value in angular if value is not None and math.isfinite(value)]
        ),
        "linear_acceleration_covariance_0": mean_or_none(
            [float(value) for value in linear if value is not None and math.isfinite(value)]
        ),
        "require_known_covariance": bool(args.require_known_covariance),
        "note": (
            "Host default covariance[0]=-1 means unknown until measured; "
            "validity enforced via diagnostics last_status bits"
        ),
    }
    if args.require_known_covariance:
        known = (
            metrics["orientation_covariance_0"] is not None
            and metrics["orientation_covariance_0"] != -1.0
            and metrics["angular_velocity_covariance_0"] is not None
            and metrics["angular_velocity_covariance_0"] != -1.0
            and metrics["linear_acceleration_covariance_0"] is not None
            and metrics["linear_acceleration_covariance_0"] != -1.0
        )
        checks = {"imu_covariance_known": known}
    else:
        # v2 acceptance: unknown (-1) is expected; still require the fields exist.
        present = all(
            sample.get("orientation_covariance_0") is not None
            and sample.get("angular_velocity_covariance_0") is not None
            and sample.get("linear_acceleration_covariance_0") is not None
            for sample in samples
        )
        checks = {"imu_covariance_fields_present": present}
    return checks, metrics


def analyze(samples, args, observed_duration, diag_snapshots=None):
    diag_snapshots = diag_snapshots or []
    finite_keys = (
        "orientation_x",
        "orientation_y",
        "orientation_z",
        "orientation_w",
        "gyro_x",
        "gyro_y",
        "gyro_z",
        "accel_x",
        "accel_y",
        "accel_z",
    )
    nonfinite_samples = sum(
        not all(math.isfinite(sample[key]) for key in finite_keys)
        for sample in samples
    )
    valid_samples = [
        sample
        for sample in samples
        if all(math.isfinite(sample[key]) for key in finite_keys)
    ]

    quaternion_norm_errors = []
    yaw_values = []
    invalid_quaternion_samples = 0
    for sample in valid_samples:
        norm = math.sqrt(
            sample["orientation_x"] ** 2
            + sample["orientation_y"] ** 2
            + sample["orientation_z"] ** 2
            + sample["orientation_w"] ** 2
        )
        if norm <= 1.0e-12:
            invalid_quaternion_samples += 1
            continue
        quaternion_norm_errors.append(abs(norm - 1.0))
        yaw_values.append(quaternion_yaw(sample))

    yaw_steps = [
        abs(shortest_angle_delta(current, previous))
        for previous, current in zip(yaw_values, yaw_values[1:])
    ]
    receipt_times = [sample["received_monotonic"] for sample in samples]
    receipt_gaps = [
        current - previous
        for previous, current in zip(receipt_times, receipt_times[1:])
    ]
    header_stamps = [sample["header_stamp_ns"] for sample in samples]
    header_deltas_ns = [
        current - previous
        for previous, current in zip(header_stamps, header_stamps[1:])
    ]
    positive_header_gaps = [delta / 1.0e9 for delta in header_deltas_ns if delta > 0]
    receipt_span = receipt_times[-1] - receipt_times[0] if len(samples) > 1 else 0.0
    measured_rate = (len(samples) - 1) / receipt_span if receipt_span > 0.0 else 0.0

    gyro_peaks = {
        axis: maximum_or_none([abs(value) for value in finite_values(valid_samples, f"gyro_{axis}")])
        for axis in "xyz"
    }
    gyro_means = {
        axis: mean_or_none(finite_values(valid_samples, f"gyro_{axis}"))
        for axis in "xyz"
    }
    gyro_stddevs = {
        axis: stddev_or_none(finite_values(valid_samples, f"gyro_{axis}"))
        for axis in "xyz"
    }
    accel_peaks = {
        axis: maximum_or_none([abs(value) for value in finite_values(valid_samples, f"accel_{axis}")])
        for axis in "xy"
    }
    accel_means = {
        axis: mean_or_none(finite_values(valid_samples, f"accel_{axis}"))
        for axis in "xyz"
    }
    accel_xy_stddevs = {
        axis: stddev_or_none(finite_values(valid_samples, f"accel_{axis}"))
        for axis in "xy"
    }
    accel_z_errors = [
        abs(value - STANDARD_GRAVITY_M_S2)
        for value in finite_values(valid_samples, "accel_z")
    ]

    unexpected_frame_ids = sorted(
        {sample["frame_id"] for sample in samples if sample["frame_id"] != args.frame_id}
    )
    maximum_receipt_gap = maximum_or_none(receipt_gaps)
    maximum_header_gap = maximum_or_none(positive_header_gaps)
    maximum_yaw_step = maximum_or_none(yaw_steps)
    maximum_quaternion_norm_error = maximum_or_none(quaternion_norm_errors)
    maximum_gyro_peak = maximum_or_none(
        [value for value in gyro_peaks.values() if value is not None]
    )
    maximum_accel_xy_peak = maximum_or_none(
        [value for value in accel_peaks.values() if value is not None]
    )
    maximum_accel_z_error = maximum_or_none(accel_z_errors)

    gyro_bias_ok = all(
        gyro_means[axis] is not None and abs(gyro_means[axis]) <= args.maximum_gyro_mean_abs_rad_s
        for axis in "xyz"
    )
    gyro_noise_ok = all(
        gyro_stddevs[axis] is not None and gyro_stddevs[axis] <= args.maximum_gyro_stddev_rad_s
        for axis in "xyz"
    )
    accel_xy_bias_ok = all(
        accel_means[axis] is not None
        and abs(accel_means[axis]) <= args.maximum_accel_xy_mean_abs_m_s2
        for axis in "xy"
    )
    accel_xy_noise_ok = all(
        accel_xy_stddevs[axis] is not None
        and accel_xy_stddevs[axis] <= args.maximum_accel_xy_stddev_m_s2
        for axis in "xy"
    )

    checks = {
        "collection_duration_complete": observed_duration >= args.duration * 0.99,
        "minimum_samples": len(samples) >= args.minimum_samples,
        "minimum_rate_hz": measured_rate >= args.minimum_rate_hz,
        "maximum_receive_gap_sec": (
            maximum_receipt_gap is not None
            and maximum_receipt_gap <= args.maximum_gap_sec
        ),
        "header_stamp_nonzero": bool(samples)
        and all(stamp > 0 for stamp in header_stamps),
        "header_stamp_strictly_increasing": len(samples) > 1
        and all(delta > 0 for delta in header_deltas_ns),
        "header_gap_sec": maximum_header_gap is not None
        and maximum_header_gap <= args.maximum_gap_sec,
        "frame_id": bool(samples) and not unexpected_frame_ids,
        "finite_values": bool(samples) and nonfinite_samples == 0,
        "normalized_orientation": bool(yaw_values)
        and invalid_quaternion_samples == 0
        and maximum_quaternion_norm_error is not None
        and maximum_quaternion_norm_error <= args.maximum_quaternion_norm_error,
        "yaw_continuity": maximum_yaw_step is not None
        and maximum_yaw_step <= args.maximum_yaw_step_rad,
        "static_angular_velocity": maximum_gyro_peak is not None
        and maximum_gyro_peak <= args.maximum_gyro_abs_rad_s,
        "horizontal_acceleration_xy": maximum_accel_xy_peak is not None
        and maximum_accel_xy_peak <= args.maximum_accel_xy_abs_m_s2,
        "gravity_acceleration_z": maximum_accel_z_error is not None
        and maximum_accel_z_error <= args.maximum_accel_z_error_m_s2,
        "gyro_bias_mean": gyro_bias_ok,
        "gyro_noise_stddev": gyro_noise_ok,
        "accel_xy_bias_mean": accel_xy_bias_ok,
        "accel_xy_noise_stddev": accel_xy_noise_ok,
    }

    diag_checks, diag_metrics = analyze_diagnostics(diag_snapshots, args)
    cov_checks, cov_metrics = analyze_covariance_mirror(valid_samples, args)
    checks.update(diag_checks)
    checks.update(cov_checks)
    if imu_publish_blocked_by_fault(diag_metrics.get("imu_diagnostic")):
        # Explicit failure name when Host drops MCU frames due to SensorFault.
        checks["imu_ros_publish_blocked_by_fault"] = False

    failures = [name for name, passed in checks.items() if not passed]

    return {
        "schema": "washbot.protocol5.imu_static.v2",
        "generated_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "topic": args.topic,
        "diagnostics_topic": getattr(args, "diagnostics_topic", "/diagnostics"),
        "result": "PASS" if not failures else "FAIL",
        "failures": failures,
        "checks": checks,
        "thresholds": {
            "requested_duration_sec": args.duration,
            "minimum_samples": args.minimum_samples,
            "minimum_rate_hz": args.minimum_rate_hz,
            "maximum_gap_sec": args.maximum_gap_sec,
            "expected_frame_id": args.frame_id,
            "maximum_quaternion_norm_error": args.maximum_quaternion_norm_error,
            "maximum_yaw_step_rad": args.maximum_yaw_step_rad,
            "maximum_gyro_abs_rad_s": args.maximum_gyro_abs_rad_s,
            "maximum_accel_xy_abs_m_s2": args.maximum_accel_xy_abs_m_s2,
            "maximum_accel_z_error_m_s2": args.maximum_accel_z_error_m_s2,
            "maximum_gyro_mean_abs_rad_s": args.maximum_gyro_mean_abs_rad_s,
            "maximum_gyro_stddev_rad_s": args.maximum_gyro_stddev_rad_s,
            "maximum_accel_xy_mean_abs_m_s2": args.maximum_accel_xy_mean_abs_m_s2,
            "maximum_accel_xy_stddev_m_s2": args.maximum_accel_xy_stddev_m_s2,
            "require_known_covariance": bool(args.require_known_covariance),
            "standard_gravity_m_s2": STANDARD_GRAVITY_M_S2,
        },
        "metrics": {
            "observed_duration_sec": observed_duration,
            "sample_count": len(samples),
            "valid_sample_count": len(valid_samples),
            "measured_rate_hz": measured_rate,
            "maximum_receive_gap_sec": maximum_receipt_gap,
            "maximum_header_gap_sec": maximum_header_gap,
            "nonincreasing_header_stamp_count": sum(
                delta <= 0 for delta in header_deltas_ns
            ),
            "nonfinite_sample_count": nonfinite_samples,
            "invalid_quaternion_sample_count": invalid_quaternion_samples,
            "unexpected_frame_ids": unexpected_frame_ids,
            "maximum_quaternion_norm_error": maximum_quaternion_norm_error,
            "maximum_yaw_step_rad": maximum_yaw_step,
            "gyro_mean_rad_s": gyro_means,
            "gyro_stddev_rad_s": gyro_stddevs,
            "gyro_peak_abs_rad_s": gyro_peaks,
            "accel_mean_m_s2": accel_means,
            "accel_xy_stddev_m_s2": accel_xy_stddevs,
            "accel_xy_peak_abs_m_s2": accel_peaks,
            "accel_z_peak_error_m_s2": maximum_accel_z_error,
            "diagnostics": diag_metrics,
            "covariance": cov_metrics,
        },
    }


def write_json(path, report):
    output = pathlib.Path(path).expanduser().resolve()
    output.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    temporary = output.with_name(f".{output.name}.tmp.{os.getpid()}")
    temporary.write_text(
        json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    temporary.chmod(0o600)
    os.replace(temporary, output)
    return output


def print_summary(report, output=None):
    metrics = report["metrics"]
    print(f"[{report['result']}] Protocol 5 IMU 静态验收 (v2)")
    if report.get("fail_fast_reason"):
        print(f"  fail_fast={report['fail_fast_reason']}")
    print(
        "  samples={sample_count} rate={rate:.3f}Hz receive_gap_max={gap}".format(
            sample_count=metrics["sample_count"],
            rate=(
                0.0
                if metrics["measured_rate_hz"] is None
                else metrics["measured_rate_hz"]
            ),
            gap=(
                "N/A"
                if metrics["maximum_receive_gap_sec"] is None
                else f"{metrics['maximum_receive_gap_sec']:.6f}s"
            ),
        )
    )
    print(
        f"  gyro_mean={metrics['gyro_mean_rad_s']} "
        f"gyro_stddev={metrics['gyro_stddev_rad_s']}"
    )
    print(
        f"  accel_mean={metrics['accel_mean_m_s2']} "
        f"accel_xy_stddev={metrics['accel_xy_stddev_m_s2']}"
    )
    diag = metrics.get("diagnostics") or {}
    print(
        f"  calib_state={diag.get('last_calib_state')} "
        f"calibrated={diag.get('last_calibrated')} "
        f"status={diag.get('last_status_raw')}"
    )
    cov = metrics.get("covariance") or {}
    print(
        f"  cov0 orient/gyro/accel="
        f"{cov.get('orientation_covariance_0')}/"
        f"{cov.get('angular_velocity_covariance_0')}/"
        f"{cov.get('linear_acceleration_covariance_0')}"
    )
    print_imu_fault_detail(diag)
    if report["failures"]:
        print("  failed_checks=" + ",".join(report["failures"]))
    if output is not None:
        print(f"  evidence={output}")


def synthetic_samples(count=200, rate_hz=50.0, broken=False):
    start = 1000.0
    start_stamp_ns = 5_000_000_000
    samples = []
    for index in range(count):
        yaw = index * 0.0001
        noise = 0.001 * math.sin(index / 7.0)
        sample = {
            "received_monotonic": start + index / rate_hz,
            "header_stamp_ns": start_stamp_ns + int(index * 1.0e9 / rate_hz),
            "frame_id": "base_link",
            "orientation_x": 0.0,
            "orientation_y": 0.0,
            "orientation_z": math.sin(yaw / 2.0),
            "orientation_w": math.cos(yaw / 2.0),
            "gyro_x": 0.001 + noise,
            "gyro_y": -0.001 - noise,
            "gyro_z": 0.002 + noise,
            "accel_x": 0.01 + noise,
            "accel_y": -0.01 - noise,
            "accel_z": STANDARD_GRAVITY_M_S2 + 0.02,
            "orientation_covariance_0": -1.0,
            "angular_velocity_covariance_0": -1.0,
            "linear_acceleration_covariance_0": -1.0,
        }
        samples.append(sample)
    if broken:
        samples[-1]["gyro_z"] = 2.0
    return samples


def synthetic_diagnostics(
    calibrated=True,
    status=0x0F,
    message="imu available",
    level=0,
    published_frames="10",
    fault_frames="0",
    valid_frames="10",
    invalid_frames="0",
    last_sequence="100",
    last_stamp_ms="1000",
):
    return [
        {
            "received_monotonic": time.monotonic(),
            "status": [
                {
                    "name": "washbot_base_driver/protocol5/imu",
                    "level": level,
                    "message": message,
                    "values": [
                        {"key": "last_calib_state", "value": "3" if calibrated else "1"},
                        {
                            "key": "last_calibrated",
                            "value": "true" if calibrated else "false",
                        },
                        {"key": "last_status", "value": hex(status)},
                        {"key": "last_saturated", "value": "false"},
                        {"key": "published_frames", "value": str(published_frames)},
                        {"key": "fault_frames", "value": str(fault_frames)},
                        {"key": "valid_frames", "value": str(valid_frames)},
                        {"key": "invalid_frames", "value": str(invalid_frames)},
                        {"key": "last_sequence", "value": str(last_sequence)},
                        {"key": "last_stamp_ms", "value": str(last_stamp_ms)},
                        {"key": "last_valid_age_ms", "value": "not_available"},
                    ],
                }
            ],
        }
    ]


def run_self_test(args):
    args.duration = 3.9
    args.minimum_samples = 190
    args.require_known_covariance = False
    passing = analyze(
        synthetic_samples(), args, 3.9, synthetic_diagnostics(calibrated=True, status=0x0F)
    )
    failing_peak = analyze(
        synthetic_samples(broken=True),
        args,
        3.9,
        synthetic_diagnostics(calibrated=True, status=0x0F),
    )
    failing_calib = analyze(
        synthetic_samples(),
        args,
        3.9,
        synthetic_diagnostics(calibrated=False, status=0x0F),
    )
    failing_bits = analyze(
        synthetic_samples(),
        args,
        3.9,
        synthetic_diagnostics(calibrated=True, status=0x03),
    )
    if passing["result"] != "PASS":
        raise RuntimeError(f"passing fixture failed: {passing['failures']}")
    if failing_peak["result"] != "FAIL" or "static_angular_velocity" not in failing_peak["failures"]:
        raise RuntimeError("failing peak fixture was not rejected")
    if "imu_calib_state_calibrated" not in failing_calib["failures"]:
        raise RuntimeError("uncalibrated fixture was not rejected")
    if "imu_status_valid_bits" not in failing_bits["failures"]:
        raise RuntimeError("incomplete status bits fixture was not rejected")
    # Known-covariance gate rejects default -1 when enabled.
    args.require_known_covariance = True
    known_fail = analyze(
        synthetic_samples(), args, 3.9, synthetic_diagnostics(calibrated=True, status=0x0F)
    )
    if "imu_covariance_known" not in known_fail["failures"]:
        raise RuntimeError("require-known-covariance did not fail on -1 defaults")
    args.require_known_covariance = False

    # SensorFault blocks ROS publish: zero samples + status 0x20.
    fault_diag = synthetic_diagnostics(
        calibrated=True,
        status=0x20,
        message="imu sensor fault",
        level=2,
        published_frames="0",
        fault_frames="100",
        valid_frames="0",
        invalid_frames="100",
        last_sequence="55234",
        last_stamp_ms="941654",
    )
    blocked = analyze([], args, 3.0, fault_diag)
    if blocked["result"] != "FAIL":
        raise RuntimeError("sensor-fault zero-sample fixture did not FAIL")
    if "imu_ros_publish_blocked_by_fault" not in blocked["failures"]:
        raise RuntimeError("sensor-fault fixture missing imu_ros_publish_blocked_by_fault")
    if "imu_status_not_fault" not in blocked["failures"]:
        raise RuntimeError("sensor-fault fixture missing imu_status_not_fault")
    fault_lines = "\n".join(
        format_imu_fault_lines(blocked["metrics"].get("diagnostics") or {})
    )
    if "SensorFault" not in fault_lines:
        raise RuntimeError("fault summary missing SensorFault decode")
    if "不是 DDS" not in fault_lines:
        raise RuntimeError("fault summary missing MCU-not-DDS hint")
    if decode_imu_status(0x20) != ["SensorFault"]:
        raise RuntimeError("decode_imu_status(0x20) unexpected")
    if set(decode_imu_status(0x0F)) != {
        "AccelValid",
        "GyroValid",
        "TiltValid",
        "YawValid",
    }:
        raise RuntimeError("decode_imu_status(0x0F) unexpected")

    print("[PASS] Protocol 5 IMU静态验收工具离线自检 (v2)")
    return 0


FAIL_FAST_IMU_SECONDS = 3.0


def collect_samples(args):
    try:
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
    except ImportError as error:
        raise RuntimeError(
            "ROS 2 Python环境不可用；请先source /opt/ros/humble/setup.bash和工作空间"
        ) from error

    class Collector(Node):
        def __init__(self):
            super().__init__("protocol5_imu_static_acceptance")
            self.samples = []
            self.diagnostics = []
            self.create_subscription(Imu, args.topic, self.on_imu, qos_profile_sensor_data)
            self.create_subscription(
                DiagnosticArray, args.diagnostics_topic, self.on_diag, 10
            )

        def on_imu(self, message):
            self.samples.append(
                {
                    "received_monotonic": time.monotonic(),
                    "header_stamp_ns": int(message.header.stamp.sec) * 1_000_000_000
                    + int(message.header.stamp.nanosec),
                    "frame_id": str(message.header.frame_id),
                    "orientation_x": float(message.orientation.x),
                    "orientation_y": float(message.orientation.y),
                    "orientation_z": float(message.orientation.z),
                    "orientation_w": float(message.orientation.w),
                    "gyro_x": float(message.angular_velocity.x),
                    "gyro_y": float(message.angular_velocity.y),
                    "gyro_z": float(message.angular_velocity.z),
                    "accel_x": float(message.linear_acceleration.x),
                    "accel_y": float(message.linear_acceleration.y),
                    "accel_z": float(message.linear_acceleration.z),
                    "orientation_covariance_0": float(message.orientation_covariance[0]),
                    "angular_velocity_covariance_0": float(
                        message.angular_velocity_covariance[0]
                    ),
                    "linear_acceleration_covariance_0": float(
                        message.linear_acceleration_covariance[0]
                    ),
                }
            )

        def on_diag(self, message):
            def level_to_int(level):
                if isinstance(level, (bytes, bytearray)):
                    return int(level[0]) if level else 0
                return int(level)

            self.diagnostics.append(
                {
                    "received_monotonic": time.monotonic(),
                    "status": [
                        {
                            "name": str(status.name),
                            "level": level_to_int(status.level),
                            "message": str(status.message),
                            "values": [
                                {"key": str(item.key), "value": str(item.value)}
                                for item in status.values
                            ],
                        }
                        for status in message.status
                    ],
                }
            )

    rclpy.init()
    node = Collector()
    started = time.monotonic()
    interrupted = False
    fail_fast_reason = None
    try:
        deadline = started + args.duration
        while rclpy.ok() and time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
            elapsed = time.monotonic() - started
            if (
                fail_fast_reason is None
                and elapsed >= FAIL_FAST_IMU_SECONDS
                and not node.samples
                and imu_publish_blocked_by_fault(extract_imu_diagnostic(node.diagnostics))
            ):
                fail_fast_reason = (
                    "no_/imu/data_within_"
                    f"{FAIL_FAST_IMU_SECONDS:.0f}s_and_protocol5/imu_reports_publish_blocked"
                )
                break
    except KeyboardInterrupt:
        interrupted = True
    finally:
        observed_duration = time.monotonic() - started
        samples = list(node.samples)
        diagnostics = list(node.diagnostics)
        node.destroy_node()
        rclpy.shutdown()
    return samples, diagnostics, observed_duration, interrupted, fail_fast_reason


def build_parser():
    parser = argparse.ArgumentParser(
        description="Protocol 5 /imu/data水平静止只读验收（含零偏/噪声与有效位）"
    )
    parser.add_argument("--topic", default="/imu/data")
    parser.add_argument("--diagnostics-topic", default="/diagnostics")
    parser.add_argument("--duration", type=positive_float, default=30.0)
    parser.add_argument("--minimum-samples", type=positive_int, default=1350)
    parser.add_argument("--minimum-rate-hz", type=positive_float, default=45.0)
    parser.add_argument("--maximum-gap-sec", type=positive_float, default=0.2)
    parser.add_argument("--frame-id", default="base_link")
    parser.add_argument(
        "--maximum-quaternion-norm-error", type=positive_float, default=0.02
    )
    parser.add_argument("--maximum-yaw-step-rad", type=positive_float, default=0.10)
    parser.add_argument(
        "--maximum-gyro-abs-rad-s", type=positive_float, default=0.10
    )
    parser.add_argument(
        "--maximum-accel-xy-abs-m-s2", type=positive_float, default=0.75
    )
    parser.add_argument(
        "--maximum-accel-z-error-m-s2", type=positive_float, default=0.75
    )
    parser.add_argument(
        "--maximum-gyro-mean-abs-rad-s", type=positive_float, default=0.02
    )
    parser.add_argument(
        "--maximum-gyro-stddev-rad-s", type=positive_float, default=0.02
    )
    parser.add_argument(
        "--maximum-accel-xy-mean-abs-m-s2", type=positive_float, default=0.30
    )
    parser.add_argument(
        "--maximum-accel-xy-stddev-m-s2", type=positive_float, default=0.15
    )
    parser.add_argument(
        "--require-known-covariance",
        action="store_true",
        help="Fail unless covariance[0] != -1 for orient/gyro/accel (later phase)",
    )
    parser.add_argument("--output")
    parser.add_argument("--self-test", action="store_true")
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    if not args.topic.startswith("/"):
        parser.error("--topic must be an absolute ROS topic")
    if not args.diagnostics_topic.startswith("/"):
        parser.error("--diagnostics-topic must be an absolute ROS topic")
    if not args.frame_id:
        parser.error("--frame-id must not be empty")
    if args.self_test:
        return run_self_test(args)
    if not args.output:
        parser.error("--output is required for live acceptance")

    try:
        samples, diagnostics, observed_duration, interrupted, fail_fast_reason = (
            collect_samples(args)
        )
    except RuntimeError as error:
        parser.exit(2, f"[错误] {error}\n")
    report = analyze(samples, args, observed_duration, diagnostics)
    report["interrupted"] = interrupted
    report["fail_fast_reason"] = fail_fast_reason
    if fail_fast_reason:
        report["checks"]["collection_duration_complete"] = False
        if "collection_duration_complete" not in report["failures"]:
            report["failures"].insert(0, "collection_duration_complete")
        report["result"] = "FAIL"
    if interrupted:
        report["checks"]["collection_duration_complete"] = False
        if "collection_duration_complete" not in report["failures"]:
            report["failures"].insert(0, "collection_duration_complete")
        report["result"] = "FAIL"
    output = write_json(args.output, report)
    print_summary(report, output)
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
