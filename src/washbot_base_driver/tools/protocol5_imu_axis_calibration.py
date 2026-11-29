#!/usr/bin/env python3
"""Protocol 5 IMU axis / sign field calibration helper.

Phases (base_link contract: +x forward, +y left, +z up; CCW yaw/gyro_z > 0):
  static   — which accel axis carries +g
  forward  — which accel axis rises on forward surge
  yaw_ccw  — which gyro axis is positive for CCW spin

Does not remapping Host-side; prints MCU remapping recipe from measured signs.
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import pathlib
import statistics
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple


STANDARD_GRAVITY_M_S2 = 9.80665
AXES = ("x", "y", "z")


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


def mean(values: Sequence[float]) -> Optional[float]:
    return statistics.fmean(values) if values else None


def quaternion_yaw(sample: dict) -> float:
    x = sample["orientation_x"]
    y = sample["orientation_y"]
    z = sample["orientation_z"]
    w = sample["orientation_w"]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def shortest_angle_delta(current: float, previous: float) -> float:
    return math.atan2(math.sin(current - previous), math.cos(current - previous))


def analyze_static(samples: Sequence[dict], gravity: float, min_abs_g: float) -> dict:
    means = {
        axis: mean([float(sample[f"accel_{axis}"]) for sample in samples])
        for axis in AXES
    }
    ranked = sorted(
        AXES,
        key=lambda axis: abs(means[axis] if means[axis] is not None else 0.0),
        reverse=True,
    )
    primary = ranked[0]
    primary_mean = means[primary]
    ok = (
        primary_mean is not None
        and abs(primary_mean) >= min_abs_g
        and abs(abs(primary_mean) - gravity) <= 1.5
    )
    sign = 0
    if primary_mean is not None and abs(primary_mean) >= min_abs_g:
        sign = 1 if primary_mean > 0.0 else -1
    conclusion = "unknown"
    if ok and primary == "z" and sign > 0:
        conclusion = "PASS_plus_z_up"
    elif ok and primary == "z" and sign < 0:
        conclusion = "NEGATE_z"
    elif ok:
        conclusion = f"MAP_chip_{primary}_to_plus_z_with_sign_{sign}"
    return {
        "phase": "static",
        "sample_count": len(samples),
        "accel_mean_m_s2": means,
        "gravity_axis": primary if ok else None,
        "gravity_sign": sign if ok else 0,
        "conclusion": conclusion,
        "pass": conclusion == "PASS_plus_z_up",
        "mcu_hint": (
            "accel/gyro/RPY: keep chip Z as base_link +z"
            if conclusion == "PASS_plus_z_up"
            else (
                "accel/gyro/RPY: negate chip Z for base_link +z"
                if conclusion == "NEGATE_z"
                else f"accel/gyro/RPY: map chip {primary}*{sign} -> base_link +z"
            )
        ),
    }


def analyze_forward(samples: Sequence[dict], min_peak: float) -> dict:
    # Use deviation from start mean as surge signature.
    if len(samples) < 5:
        return {
            "phase": "forward",
            "sample_count": len(samples),
            "pass": False,
            "conclusion": "insufficient_samples",
            "mcu_hint": "collect longer forward surge",
        }
    baseline = {
        axis: mean([float(sample[f"accel_{axis}"]) for sample in samples[: max(3, len(samples) // 10)]])
        for axis in AXES
    }
    peaks = {}
    for axis in AXES:
        deltas = [
            float(sample[f"accel_{axis}"]) - (baseline[axis] or 0.0)
            for sample in samples
        ]
        peaks[axis] = max(deltas, key=lambda value: abs(value))
    primary = max(AXES, key=lambda axis: abs(peaks[axis]))
    peak = peaks[primary]
    ok = abs(peak) >= min_peak
    sign = 1 if peak > 0.0 else -1
    conclusion = "unknown"
    if ok and primary == "x" and sign > 0:
        conclusion = "PASS_plus_x_forward"
    elif ok and primary == "x" and sign < 0:
        conclusion = "NEGATE_x"
    elif ok:
        conclusion = f"MAP_chip_{primary}_to_plus_x_with_sign_{sign}"
    return {
        "phase": "forward",
        "sample_count": len(samples),
        "baseline_accel_m_s2": baseline,
        "surge_peak_delta_m_s2": peaks,
        "forward_axis": primary if ok else None,
        "forward_sign": sign if ok else 0,
        "conclusion": conclusion,
        "pass": conclusion == "PASS_plus_x_forward",
        "mcu_hint": (
            "keep chip X as base_link +x"
            if conclusion == "PASS_plus_x_forward"
            else (
                "negate chip X for base_link +x"
                if conclusion == "NEGATE_x"
                else f"map chip {primary}*{sign} -> base_link +x"
            )
        ),
    }


def analyze_yaw_ccw(samples: Sequence[dict], min_peak: float) -> dict:
    if len(samples) < 5:
        return {
            "phase": "yaw_ccw",
            "sample_count": len(samples),
            "pass": False,
            "conclusion": "insufficient_samples",
            "mcu_hint": "collect longer CCW spin",
        }
    peaks = {
        axis: max(
            (float(sample[f"gyro_{axis}"]) for sample in samples),
            key=lambda value: abs(value),
        )
        for axis in AXES
    }
    primary = max(AXES, key=lambda axis: abs(peaks[axis]))
    peak = peaks[primary]
    ok = abs(peak) >= min_peak
    sign = 1 if peak > 0.0 else -1
    yaws = []
    for sample in samples:
        ox = sample["orientation_x"]
        oy = sample["orientation_y"]
        oz = sample["orientation_z"]
        ow = sample["orientation_w"]
        if not all(math.isfinite(value) for value in (ox, oy, oz, ow)):
            continue
        norm = math.sqrt(ox * ox + oy * oy + oz * oz + ow * ow)
        if abs(norm - 1.0) < 0.05:
            yaws.append(quaternion_yaw(sample))
    yaw_delta = 0.0
    if len(yaws) >= 2:
        yaw_delta = sum(
            shortest_angle_delta(current, previous)
            for previous, current in zip(yaws, yaws[1:])
        )
    conclusion = "unknown"
    if ok and primary == "z" and sign > 0:
        conclusion = "PASS_plus_gyro_z_ccw"
    elif ok and primary == "z" and sign < 0:
        conclusion = "NEGATE_gyro_z_and_yaw"
    elif ok:
        conclusion = f"MAP_chip_{primary}_to_plus_z_rot_with_sign_{sign}"
    return {
        "phase": "yaw_ccw",
        "sample_count": len(samples),
        "gyro_peak_rad_s": peaks,
        "rotation_axis": primary if ok else None,
        "rotation_sign": sign if ok else 0,
        "yaw_net_delta_rad": yaw_delta,
        "yaw_increases_with_ccw": yaw_delta > 0.05,
        "conclusion": conclusion,
        "pass": conclusion == "PASS_plus_gyro_z_ccw",
        "mcu_hint": (
            "keep chip Z rotation as base_link +gyro_z / +yaw"
            if conclusion == "PASS_plus_gyro_z_ccw"
            else (
                "negate chip Z rotation and yaw for base_link"
                if conclusion == "NEGATE_gyro_z_and_yaw"
                else f"map chip {primary}*{sign} -> base_link +gyro_z/+yaw"
            )
        ),
    }


def derive_y_from_right_hand(static_report: dict, forward_report: dict) -> dict:
    if not static_report.get("pass") and static_report.get("gravity_axis") != "z":
        # Still can suggest if we know z and x mappings.
        pass
    z_axis = static_report.get("gravity_axis")
    z_sign = static_report.get("gravity_sign") or 0
    x_axis = forward_report.get("forward_axis")
    x_sign = forward_report.get("forward_sign") or 0
    if z_axis is None or x_axis is None or z_sign == 0 or x_sign == 0:
        return {
            "phase": "y_from_right_hand",
            "pass": False,
            "conclusion": "need_static_and_forward_first",
            "mcu_hint": "complete static (+z) and forward (+x) before deriving +y",
        }
    if z_axis == "z" and z_sign > 0 and x_axis == "x" and x_sign > 0:
        return {
            "phase": "y_from_right_hand",
            "pass": True,
            "conclusion": "PASS_plus_y_left",
            "mcu_hint": "keep chip Y as base_link +y (left)",
            "derived": "+y = +z × +x => vehicle left",
        }
    return {
        "phase": "y_from_right_hand",
        "pass": False,
        "conclusion": "DERIVE_after_mcu_fixes_z_and_x",
        "mcu_hint": (
            f"after mapping chip {z_axis}*{z_sign}->+z and "
            f"chip {x_axis}*{x_sign}->+x, set +y by right-hand rule"
        ),
        "derived": "+y = +z × +x",
    }


def build_mcu_recipe(reports: Dict[str, dict]) -> dict:
    lines = []
    for key in ("static", "forward", "y_from_right_hand", "yaw_ccw"):
        report = reports.get(key) or {}
        if report.get("mcu_hint"):
            lines.append(f"{key}: {report['mcu_hint']}")
    all_pass = all(
        bool((reports.get(key) or {}).get("pass"))
        for key in ("static", "forward", "yaw_ccw")
    )
    return {
        "host_must_not_remap": True,
        "apply_on": "MCU install-axis map before IMU_STATE encode",
        "same_matrix_for": ["accel", "gyro", "roll", "pitch", "yaw"],
        "hints": lines,
        "ready_for_signoff": all_pass and bool((reports.get("y_from_right_hand") or {}).get("pass")),
    }


def imu_components_available(message) -> bool:
    """ROS IMU -1 means a component is unavailable, not a numeric sample."""
    covariances = (message.orientation_covariance, message.angular_velocity_covariance,
                   message.linear_acceleration_covariance)
    if any(not math.isfinite(float(c[0])) or float(c[0]) < 0.0 for c in covariances):
        return False
    values = (message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w,
              message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z,
              message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z)
    if not all(math.isfinite(float(v)) for v in values):
        return False
    return sum(float(v) * float(v) for v in values[:4]) > 1.0e-12


def collect_samples(topic: str, duration: float) -> Tuple[List[dict], float, bool]:
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
    except ImportError as error:
        raise RuntimeError(
            "ROS 2 Python unavailable; source /opt/ros/humble and the workspace"
        ) from error

    class Collector(Node):
        def __init__(self):
            super().__init__("protocol5_imu_axis_calibration")
            self.samples: List[dict] = []
            self.create_subscription(Imu, topic, self.on_imu, qos_profile_sensor_data)

        def on_imu(self, message):
            if not imu_components_available(message):
                return
            self.samples.append(
                {
                    "received_monotonic": time.monotonic(),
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
                }
            )

    rclpy.init()
    node = Collector()
    started = time.monotonic()
    interrupted = False
    try:
        deadline = started + duration
        while rclpy.ok() and time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
    except KeyboardInterrupt:
        interrupted = True
    finally:
        observed = time.monotonic() - started
        samples = list(node.samples)
        node.destroy_node()
        rclpy.shutdown()
    return samples, observed, interrupted


def wait_enter(prompt: str, assume_yes: bool) -> None:
    if assume_yes:
        print(f"[auto] {prompt}")
        return
    try:
        input(prompt)
    except EOFError as error:
        raise RuntimeError("stdin closed while waiting for operator confirm") from error


def make_fixture_samples(kind: str) -> List[dict]:
    samples = []
    now = time.monotonic()
    for index in range(50):
        sample = {
            "received_monotonic": now + index * 0.02,
            "frame_id": "base_link",
            "orientation_x": 0.0,
            "orientation_y": 0.0,
            "orientation_z": 0.0,
            "orientation_w": 1.0,
            "gyro_x": 0.0,
            "gyro_y": 0.0,
            "gyro_z": 0.0,
            "accel_x": 0.0,
            "accel_y": 0.0,
            "accel_z": STANDARD_GRAVITY_M_S2,
        }
        if kind == "static_ok":
            pass
        elif kind == "static_neg_z":
            sample["accel_z"] = -STANDARD_GRAVITY_M_S2
        elif kind == "forward_ok":
            sample["accel_x"] = 1.2 if 10 <= index <= 20 else 0.0
            sample["accel_z"] = STANDARD_GRAVITY_M_S2
        elif kind == "forward_neg_x":
            sample["accel_x"] = -1.2 if 10 <= index <= 20 else 0.0
            sample["accel_z"] = STANDARD_GRAVITY_M_S2
        elif kind == "yaw_ccw_ok":
            sample["gyro_z"] = 0.4
            yaw = 0.02 * index
            sample["orientation_z"] = math.sin(yaw / 2.0)
            sample["orientation_w"] = math.cos(yaw / 2.0)
        elif kind == "yaw_cw_wrong":
            sample["gyro_z"] = -0.4
        else:
            raise ValueError(kind)
        samples.append(sample)
    return samples


def run_self_test() -> int:
    static_ok = analyze_static(
        make_fixture_samples("static_ok"), STANDARD_GRAVITY_M_S2, 8.0
    )
    assert static_ok["pass"], static_ok
    static_bad = analyze_static(
        make_fixture_samples("static_neg_z"), STANDARD_GRAVITY_M_S2, 8.0
    )
    assert static_bad["conclusion"] == "NEGATE_z", static_bad
    forward_ok = analyze_forward(make_fixture_samples("forward_ok"), 0.5)
    assert forward_ok["pass"], forward_ok
    forward_bad = analyze_forward(make_fixture_samples("forward_neg_x"), 0.5)
    assert forward_bad["conclusion"] == "NEGATE_x", forward_bad
    y_ok = derive_y_from_right_hand(static_ok, forward_ok)
    assert y_ok["pass"], y_ok
    yaw_ok = analyze_yaw_ccw(make_fixture_samples("yaw_ccw_ok"), 0.2)
    assert yaw_ok["pass"], yaw_ok
    yaw_bad = analyze_yaw_ccw(make_fixture_samples("yaw_cw_wrong"), 0.2)
    assert yaw_bad["conclusion"] == "NEGATE_gyro_z_and_yaw", yaw_bad
    recipe = build_mcu_recipe(
        {
            "static": static_ok,
            "forward": forward_ok,
            "y_from_right_hand": y_ok,
            "yaw_ccw": yaw_ok,
        }
    )
    assert recipe["ready_for_signoff"]
    print("[PASS] Protocol 5 IMU轴向标定工具离线自检")
    return 0


def analyze_static_json(path: pathlib.Path) -> dict:
    payload = json.loads(path.read_text(encoding="utf-8"))
    metrics = payload.get("metrics") or {}
    accel = metrics.get("accel_mean_m_s2") or {}
    # Reconstruct one synthetic sample mean for reuse of analyzer.
    sample = {
        "accel_x": float(accel.get("x", 0.0)),
        "accel_y": float(accel.get("y", 0.0)),
        "accel_z": float(accel.get("z", 0.0)),
        "gyro_x": 0.0,
        "gyro_y": 0.0,
        "gyro_z": 0.0,
        "orientation_x": 0.0,
        "orientation_y": 0.0,
        "orientation_z": 0.0,
        "orientation_w": 1.0,
        "frame_id": (payload.get("thresholds") or {}).get("frame_id", "base_link"),
        "received_monotonic": 0.0,
    }
    report = analyze_static([sample] * 10, STANDARD_GRAVITY_M_S2, 8.0)
    report["source_json"] = str(path)
    report["source_result"] = payload.get("result")
    return report


def write_report(output: pathlib.Path, report: dict) -> None:
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        json.dumps(report, indent=2, ensure_ascii=False, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(f"报告: {output}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Protocol 5 IMU 轴向/符号实车标定助手（Host只观察，映射改MCU）"
    )
    parser.add_argument(
        "--phase",
        choices=("static", "forward", "yaw_ccw", "guided", "from-static-json"),
        default="guided",
    )
    parser.add_argument("--topic", default="/imu/data")
    parser.add_argument("--duration", type=positive_float, default=8.0)
    parser.add_argument("--forward-min-peak", type=positive_float, default=0.4)
    parser.add_argument("--yaw-min-peak", type=positive_float, default=0.15)
    parser.add_argument("--gravity-min-abs", type=positive_float, default=8.0)
    parser.add_argument("--output")
    parser.add_argument("--static-json", type=pathlib.Path)
    parser.add_argument("--assume-yes", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    if args.self_test:
        return run_self_test()
    if not args.topic.startswith("/"):
        parser.error("--topic must be absolute")

    reports: Dict[str, dict] = {}
    interrupted = False

    if args.phase == "from-static-json":
        if args.static_json is None or not args.static_json.is_file():
            parser.error("--static-json must point to an existing file")
        reports["static"] = analyze_static_json(args.static_json)
    elif args.phase == "static":
        wait_enter("车水平静放后按 Enter 开始采集...", args.assume_yes)
        samples, duration, interrupted = collect_samples(args.topic, args.duration)
        reports["static"] = analyze_static(
            samples, STANDARD_GRAVITY_M_S2, args.gravity_min_abs
        )
        reports["static"]["observed_duration_sec"] = duration
    elif args.phase == "forward":
        wait_enter(
            "准备短距前冲（模式26），按 Enter 后开始采集并立即前进/急刹...",
            args.assume_yes,
        )
        samples, duration, interrupted = collect_samples(args.topic, args.duration)
        reports["forward"] = analyze_forward(samples, args.forward_min_peak)
        reports["forward"]["observed_duration_sec"] = duration
    elif args.phase == "yaw_ccw":
        wait_enter(
            "准备原地逆时针慢转（模式26），按 Enter 后开始采集并立即转车...",
            args.assume_yes,
        )
        samples, duration, interrupted = collect_samples(args.topic, args.duration)
        reports["yaw_ccw"] = analyze_yaw_ccw(samples, args.yaw_min_peak)
        reports["yaw_ccw"]["observed_duration_sec"] = duration
    else:  # guided
        wait_enter("【1/3 静态】车水平静放后按 Enter...", args.assume_yes)
        samples, duration, interrupted = collect_samples(args.topic, args.duration)
        reports["static"] = analyze_static(
            samples, STANDARD_GRAVITY_M_S2, args.gravity_min_abs
        )
        reports["static"]["observed_duration_sec"] = duration
        print(json.dumps(reports["static"], ensure_ascii=False, indent=2))

        wait_enter(
            "【2/3 前冲】模式26短距前进/急刹；按 Enter 后开始采集...",
            args.assume_yes,
        )
        samples, duration, interrupted = collect_samples(
            args.topic, max(args.duration, 6.0)
        )
        reports["forward"] = analyze_forward(samples, args.forward_min_peak)
        reports["forward"]["observed_duration_sec"] = duration
        print(json.dumps(reports["forward"], ensure_ascii=False, indent=2))

        reports["y_from_right_hand"] = derive_y_from_right_hand(
            reports["static"], reports["forward"]
        )
        print(json.dumps(reports["y_from_right_hand"], ensure_ascii=False, indent=2))

        wait_enter(
            "【3/3 逆时针转】模式26原地逆时针慢转；按 Enter 后开始采集...",
            args.assume_yes,
        )
        samples, duration, interrupted = collect_samples(
            args.topic, max(args.duration, 8.0)
        )
        reports["yaw_ccw"] = analyze_yaw_ccw(samples, args.yaw_min_peak)
        reports["yaw_ccw"]["observed_duration_sec"] = duration
        print(json.dumps(reports["yaw_ccw"], ensure_ascii=False, indent=2))

    if "static" in reports and "forward" in reports and "y_from_right_hand" not in reports:
        reports["y_from_right_hand"] = derive_y_from_right_hand(
            reports["static"], reports["forward"]
        )

    recipe = build_mcu_recipe(reports)
    final = {
        "generated_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "topic": args.topic,
        "interrupted": interrupted,
        "phases": reports,
        "mcu_recipe": recipe,
        "result": "PASS" if recipe.get("ready_for_signoff") else "INCOMPLETE",
    }
    print(json.dumps(final["mcu_recipe"], ensure_ascii=False, indent=2))
    print(f"result={final['result']}")

    if args.output:
        write_report(pathlib.Path(args.output), final)
    return 0 if final["result"] == "PASS" or args.phase in (
        "static",
        "forward",
        "yaw_ccw",
        "from-static-json",
    ) else 1


if __name__ == "__main__":
    sys.exit(main())
