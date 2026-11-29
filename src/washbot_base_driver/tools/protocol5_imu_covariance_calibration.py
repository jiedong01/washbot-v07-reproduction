#!/usr/bin/env python3
"""Protocol 5 IMU covariance calibration (Host yaml).

Phases:
  static — level still collection (default)
  slow   — low-speed forward + CCW spin profile while recording
  merge  — max(static, slow, LSB) without live ROS

Writes imu_*_covariance into base_driver_protocol5.yaml when --apply-yaml is set.
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import os
import pathlib
import re
import statistics
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple


STANDARD_GRAVITY_M_S2 = 9.80665
GYRO_LSB_RAD_S = 0.001
ACCEL_LSB_M_S2 = 0.001
RPY_LSB_RAD = 0.001
GYRO_VAR_FLOOR = GYRO_LSB_RAD_S ** 2
ACCEL_VAR_FLOOR = ACCEL_LSB_M_S2 ** 2
RPY_VAR_FLOOR = RPY_LSB_RAD ** 2
COV_KEYS = (
    "imu_orientation_covariance",
    "imu_angular_velocity_covariance",
    "imu_linear_acceleration_covariance",
)
DIAG_IDX = (0, 4, 8)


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


def variance_or_none(values: Sequence[float]) -> Optional[float]:
    if len(values) < 2:
        return None
    return statistics.pvariance(values)


def mean_or_none(values: Sequence[float]) -> Optional[float]:
    return statistics.fmean(values) if values else None


def apply_floor(measured: Optional[float], floor: float) -> Tuple[float, bool]:
    if measured is None or not math.isfinite(measured) or measured < 0.0:
        return floor, True
    if measured < floor:
        return floor, True
    return measured, False


def diagonal_covariance(xx: float, yy: float, zz: float) -> List[float]:
    return [xx, 0.0, 0.0, 0.0, yy, 0.0, 0.0, 0.0, zz]


def quaternion_to_rpy(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def unwrap_angles(values: Sequence[float]) -> List[float]:
    if not values:
        return []
    out = [values[0]]
    for value in values[1:]:
        delta = math.atan2(math.sin(value - out[-1]), math.cos(value - out[-1]))
        out.append(out[-1] + delta)
    return out


def residual_about_mean(values: Sequence[float]) -> List[float]:
    if not values:
        return []
    mean = statistics.fmean(values)
    return [value - mean for value in values]


def estimate_from_samples(samples: Sequence[dict]) -> dict:
    gyro = {axis: [float(sample[f"gyro_{axis}"]) for sample in samples] for axis in "xyz"}
    accel = {axis: [float(sample[f"accel_{axis}"]) for sample in samples] for axis in "xyz"}
    rolls: List[float] = []
    pitches: List[float] = []
    yaws: List[float] = []
    for sample in samples:
        roll, pitch, yaw = quaternion_to_rpy(
            sample["orientation_x"],
            sample["orientation_y"],
            sample["orientation_z"],
            sample["orientation_w"],
        )
        rolls.append(roll)
        pitches.append(pitch)
        yaws.append(yaw)
    yaws_unwrapped = unwrap_angles(yaws)

    measured = {
        "gyro": {axis: variance_or_none(gyro[axis]) for axis in "xyz"},
        "accel": {
            "x": variance_or_none(accel["x"]),
            "y": variance_or_none(accel["y"]),
            "z": variance_or_none(residual_about_mean(accel["z"])),
        },
        "rpy": {
            "roll": variance_or_none(residual_about_mean(rolls)),
            "pitch": variance_or_none(residual_about_mean(pitches)),
            "yaw": variance_or_none(residual_about_mean(yaws_unwrapped)),
        },
    }
    means = {
        "gyro": {axis: mean_or_none(gyro[axis]) for axis in "xyz"},
        "accel": {axis: mean_or_none(accel[axis]) for axis in "xyz"},
        "rpy": {
            "roll": mean_or_none(rolls),
            "pitch": mean_or_none(pitches),
            "yaw": mean_or_none(yaws_unwrapped),
        },
    }

    floors_hit = {"gyro": {}, "accel": {}, "rpy": {}}
    gyro_diag = {}
    for axis in "xyz":
        value, hit = apply_floor(measured["gyro"][axis], GYRO_VAR_FLOOR)
        gyro_diag[axis] = value
        floors_hit["gyro"][axis] = hit
    accel_diag = {}
    for axis in "xyz":
        value, hit = apply_floor(measured["accel"][axis], ACCEL_VAR_FLOOR)
        accel_diag[axis] = value
        floors_hit["accel"][axis] = hit
    rpy_diag = {}
    for axis, key in (("x", "roll"), ("y", "pitch"), ("z", "yaw")):
        value, hit = apply_floor(measured["rpy"][key], RPY_VAR_FLOOR)
        rpy_diag[axis] = value
        floors_hit["rpy"][key] = hit

    angular = diagonal_covariance(gyro_diag["x"], gyro_diag["y"], gyro_diag["z"])
    linear = diagonal_covariance(accel_diag["x"], accel_diag["y"], accel_diag["z"])
    orientation = diagonal_covariance(rpy_diag["x"], rpy_diag["y"], rpy_diag["z"])

    return {
        "sample_count": len(samples),
        "means": means,
        "measured_variance": measured,
        "floors": {
            "gyro_rad2_s2": GYRO_VAR_FLOOR,
            "accel_m2_s4": ACCEL_VAR_FLOOR,
            "rpy_rad2": RPY_VAR_FLOOR,
        },
        "floor_applied": floors_hit,
        "imu_angular_velocity_covariance": angular,
        "imu_linear_acceleration_covariance": linear,
        "imu_orientation_covariance": orientation,
        "ekf_critical_gyro_z_variance": angular[8],
    }


def load_estimate_from_report(path: pathlib.Path) -> dict:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if "estimate" in payload:
        return payload["estimate"]
    if "final_estimate" in payload:
        return payload["final_estimate"]
    raise RuntimeError(f"no estimate in {path}")


def merge_estimates(static_est: dict, slow_est: dict) -> Tuple[dict, dict]:
    floors = {
        "imu_orientation_covariance": RPY_VAR_FLOOR,
        "imu_angular_velocity_covariance": GYRO_VAR_FLOOR,
        "imu_linear_acceleration_covariance": ACCEL_VAR_FLOOR,
    }
    comparison: Dict[str, dict] = {}
    final: Dict[str, List[float]] = {}
    raised = {}
    for key in COV_KEYS:
        static_cov = list(static_est[key])
        slow_cov = list(slow_est[key])
        out = [0.0] * 9
        per_axis = {}
        for idx, axis in zip(DIAG_IDX, "xyz"):
            floor = floors[key]
            chosen = max(static_cov[idx], slow_cov[idx], floor)
            out[idx] = chosen
            per_axis[axis] = {
                "static": static_cov[idx],
                "slow": slow_cov[idx],
                "floor": floor,
                "final": chosen,
                "raised_by_slow": slow_cov[idx] > static_cov[idx] + 1e-18,
            }
        comparison[key] = per_axis
        final[key] = out
        raised[key] = any(item["raised_by_slow"] for item in per_axis.values())

    merged = {
        "sample_count_static": static_est.get("sample_count"),
        "sample_count_slow": slow_est.get("sample_count"),
        "imu_orientation_covariance": final["imu_orientation_covariance"],
        "imu_angular_velocity_covariance": final["imu_angular_velocity_covariance"],
        "imu_linear_acceleration_covariance": final["imu_linear_acceleration_covariance"],
        "ekf_critical_gyro_z_variance": final["imu_angular_velocity_covariance"][8],
        "raised_by_slow": raised,
        "rule": "final=max(static,slow,LSB_floor)",
    }
    return merged, comparison


def format_cov_value(value: float) -> str:
    if value == 0.0:
        return "0.0"
    text = f"{value:.8g}"
    if "." not in text and "e" not in text.lower():
        text += ".0"
    return text


def format_block(values: Sequence[float], indent: str) -> str:
    rows = [
        ", ".join(format_cov_value(v) for v in values[0:3]),
        ", ".join(format_cov_value(v) for v in values[3:6]),
        ", ".join(format_cov_value(v) for v in values[6:9]),
    ]
    return f"[{rows[0]},\n{indent}{rows[1]},\n{indent}{rows[2]}]"


def format_yaml_list(values: Sequence[float]) -> str:
    return format_block(values, "                                      ")


def yaml_snippet(estimate: dict) -> str:
    return (
        "    imu_orientation_covariance: "
        f"{format_yaml_list(estimate['imu_orientation_covariance'])}\n"
        "    imu_angular_velocity_covariance: "
        f"{format_yaml_list(estimate['imu_angular_velocity_covariance'])}\n"
        "    imu_linear_acceleration_covariance: "
        f"{format_yaml_list(estimate['imu_linear_acceleration_covariance'])}\n"
    )


def replace_covariance_block(text: str, key: str, values: Sequence[float]) -> str:
    pattern = re.compile(
        rf"(^[ \t]*{re.escape(key)}:[ \t]*)\[.*?\]",
        re.MULTILINE | re.DOTALL,
    )
    indents = {
        "imu_orientation_covariance": "                                 ",
        "imu_angular_velocity_covariance": "                                      ",
        "imu_linear_acceleration_covariance": "                                         ",
    }
    formatted = format_block(values, indents[key])
    match = pattern.search(text)
    if not match:
        raise RuntimeError(f"key not found in yaml: {key}")
    return text[: match.start()] + match.group(1) + formatted + text[match.end() :]


def apply_yaml(path: pathlib.Path, estimate: dict) -> None:
    text = path.read_text(encoding="utf-8")
    for key in COV_KEYS:
        text = replace_covariance_block(text, key, estimate[key])
    for key in COV_KEYS:
        block = text.split(f"{key}:", 1)[1]
        if re.search(r"\[\s*-1(?:\.0+)?\s*,", block):
            raise RuntimeError(f"apply left unknown -1 in {key}")
    temporary = path.with_name(f".{path.name}.tmp.{os.getpid()}")
    temporary.write_text(text, encoding="utf-8")
    os.replace(temporary, path)


def write_json(path: pathlib.Path, report: dict) -> pathlib.Path:
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp.{os.getpid()}")
    temporary.write_text(
        json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    temporary.chmod(0o600)
    os.replace(temporary, path)
    return path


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
            "ROS 2 Python unavailable; source humble and workspace"
        ) from error

    class Collector(Node):
        def __init__(self):
            super().__init__("protocol5_imu_covariance_calibration")
            self.samples: List[dict] = []
            self.create_subscription(Imu, topic, self.on_imu, qos_profile_sensor_data)

        def on_imu(self, message):
            if not imu_components_available(message):
                return
            self.samples.append(
                {
                    "received_monotonic": time.monotonic(),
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


def collect_samples_slow(
    topic: str,
    cmd_topic: str,
    vx: float,
    wz: float,
    forward_sec: float,
    spin_sec: float,
) -> Tuple[List[dict], float, bool, dict]:
    """Rearm + MODE 1 RUNNING, then forward/stop/spin/stop while recording IMU."""
    try:
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        from std_msgs.msg import UInt8, UInt64
        from washbot_msgs.msg import BaseLinkState, SystemState
    except ImportError as error:
        raise RuntimeError(
            "ROS 2 / washbot_msgs unavailable; source humble and workspace"
        ) from error

    class Runner(Node):
        def __init__(self):
            super().__init__("protocol5_imu_covariance_slow")
            self.samples: List[dict] = []
            self.link = None
            self.system = None
            self.create_subscription(Imu, topic, self.on_imu, qos_profile_sensor_data)
            self.create_subscription(BaseLinkState, "/base/link_state", self.on_link, 10)
            self.create_subscription(SystemState, "/base/system_state", self.on_sys, 10)
            self.cmd = self.create_publisher(Twist, cmd_topic, 10)
            self.mode = self.create_publisher(UInt8, "/base/mode_command", 10)
            self.rearm = self.create_publisher(UInt64, "/base/communication_rearm_ack", 10)

        def on_imu(self, message):
            if not imu_components_available(message):
                return
            self.samples.append(
                {
                    "received_monotonic": time.monotonic(),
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

        def on_link(self, message):
            self.link = message

        def on_sys(self, message):
            self.system = message

        def spin_for(self, seconds: float):
            end = time.time() + seconds
            while time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.05)

        def stop(self):
            twist = Twist()
            for _ in range(15):
                self.cmd.publish(twist)
                rclpy.spin_once(self, timeout_sec=0.02)

        def drive(self, linear_x: float, angular_z: float, seconds: float):
            twist = Twist()
            twist.linear.x = linear_x
            twist.angular.z = angular_z
            end = time.time() + seconds
            while time.time() < end:
                self.cmd.publish(twist)
                rclpy.spin_once(self, timeout_sec=0.05)
            self.stop()

    rclpy.init()
    node = Runner()
    interrupted = False
    motion_meta = {"rearmed": False, "mode_running": False, "vx": vx, "wz": wz}
    started = time.monotonic()
    try:
        node.spin_for(1.0)
        if node.link is None or node.system is None:
            raise RuntimeError("missing /base/link_state or /base/system_state")
        if node.link.communication_rearm_required:
            ack = UInt64()
            ack.data = int(node.link.command_generation)
            for _ in range(8):
                node.rearm.publish(ack)
                rclpy.spin_once(node, timeout_sec=0.05)
            node.spin_for(0.5)
            motion_meta["rearmed"] = True
        mode_msg = UInt8()
        mode_msg.data = 1
        deadline = time.time() + 15.0
        while time.time() < deadline:
            node.mode.publish(mode_msg)
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.system and node.system.mode == 1 and node.system.state == 2:
                motion_meta["mode_running"] = True
                break
        if node.link and node.link.communication_rearm_required:
            ack = UInt64()
            ack.data = int(node.link.command_generation)
            for _ in range(8):
                node.rearm.publish(ack)
                rclpy.spin_once(node, timeout_sec=0.05)
            node.spin_for(0.5)
            motion_meta["rearmed"] = True

        node.samples.clear()
        node.drive(vx, 0.0, forward_sec)
        node.spin_for(1.0)
        node.drive(0.0, wz, spin_sec)
        node.spin_for(1.0)
    except KeyboardInterrupt:
        interrupted = True
    finally:
        try:
            node.stop()
        except Exception:
            pass
        observed = time.monotonic() - started
        samples = list(node.samples)
        node.destroy_node()
        rclpy.shutdown()
    return samples, observed, interrupted, motion_meta


def make_fixture(kind: str, count: int = 200) -> List[dict]:
    samples = []
    now = time.monotonic()
    for index in range(count):
        if kind == "noise":
            noise = 0.01 * math.sin(index / 5.0)
            gyro = 0.02 * math.sin(index / 3.0)
            sample = {
                "received_monotonic": now + index * 0.02,
                "orientation_x": 0.0,
                "orientation_y": 0.0,
                "orientation_z": math.sin((0.001 * index) / 2.0),
                "orientation_w": math.cos((0.001 * index) / 2.0),
                "gyro_x": gyro,
                "gyro_y": -gyro,
                "gyro_z": gyro * 0.5,
                "accel_x": noise,
                "accel_y": -noise,
                "accel_z": STANDARD_GRAVITY_M_S2 + noise,
            }
        elif kind == "zero_gyro":
            sample = {
                "received_monotonic": now + index * 0.02,
                "orientation_x": 0.0,
                "orientation_y": 0.0,
                "orientation_z": 0.0,
                "orientation_w": 1.0,
                "gyro_x": 0.0,
                "gyro_y": 0.0,
                "gyro_z": 0.0,
                "accel_x": 0.01,
                "accel_y": -0.01,
                "accel_z": STANDARD_GRAVITY_M_S2,
            }
        elif kind == "slow_noisy":
            noise = 0.05 * math.sin(index / 4.0)
            gyro = 0.08 * math.sin(index / 2.0)
            sample = {
                "received_monotonic": now + index * 0.02,
                "orientation_x": 0.0,
                "orientation_y": 0.0,
                "orientation_z": math.sin((0.002 * index) / 2.0),
                "orientation_w": math.cos((0.002 * index) / 2.0),
                "gyro_x": gyro,
                "gyro_y": -gyro,
                "gyro_z": gyro,
                "accel_x": noise,
                "accel_y": -noise,
                "accel_z": STANDARD_GRAVITY_M_S2 + noise,
            }
        else:
            raise ValueError(kind)
        samples.append(sample)
    return samples


def run_self_test() -> int:
    noisy = estimate_from_samples(make_fixture("noise"))
    assert noisy["imu_angular_velocity_covariance"][0] > 0.0
    zeroed = estimate_from_samples(make_fixture("zero_gyro"))
    assert zeroed["floor_applied"]["gyro"]["z"] is True
    slow = estimate_from_samples(make_fixture("slow_noisy"))
    merged, comparison = merge_estimates(zeroed, slow)
    assert merged["imu_angular_velocity_covariance"][8] == max(
        zeroed["imu_angular_velocity_covariance"][8],
        slow["imu_angular_velocity_covariance"][8],
        GYRO_VAR_FLOOR,
    )
    assert comparison["imu_angular_velocity_covariance"]["z"]["raised_by_slow"]
    import tempfile

    original = (
        "    imu_orientation_covariance: [-1.0, 0.0, 0.0,\n"
        "                                 0.0, 0.0, 0.0,\n"
        "                                 0.0, 0.0, 0.0]\n"
        "    imu_angular_velocity_covariance: [-1.0, 0.0, 0.0,\n"
        "                                      0.0, 0.0, 0.0,\n"
        "                                      0.0, 0.0, 0.0]\n"
        "    imu_linear_acceleration_covariance: [-1.0, 0.0, 0.0,\n"
        "                                         0.0, 0.0, 0.0,\n"
        "                                         0.0, 0.0, 0.0]\n"
    )
    with tempfile.TemporaryDirectory() as tmp:
        path = pathlib.Path(tmp) / "base_driver_protocol5.yaml"
        path.write_text(original, encoding="utf-8")
        apply_yaml(path, merged)
        text = path.read_text(encoding="utf-8")
        assert "-1.0" not in text
    print("[PASS] Protocol 5 IMU协方差标定工具离线自检（含slow/merge）")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Protocol 5 IMU 协方差标定（static / slow / merge）"
    )
    parser.add_argument(
        "--phase", choices=("static", "slow", "merge"), default="static"
    )
    parser.add_argument("--topic", default="/imu/data")
    parser.add_argument("--cmd-topic", default="/cmd_vel_real_test")
    parser.add_argument("--duration", type=positive_float, default=30.0)
    parser.add_argument("--minimum-samples", type=positive_int, default=1000)
    parser.add_argument("--forward-sec", type=positive_float, default=8.0)
    parser.add_argument("--spin-sec", type=positive_float, default=8.0)
    parser.add_argument("--vx", type=positive_float, default=0.05)
    parser.add_argument("--wz", type=positive_float, default=0.10)
    parser.add_argument("--static-json", type=pathlib.Path)
    parser.add_argument("--slow-json", type=pathlib.Path)
    parser.add_argument("--output")
    parser.add_argument("--apply-yaml", type=pathlib.Path)
    parser.add_argument("--self-test", action="store_true")
    return parser


def main() -> int:
    parser = build_parser()
    arguments = sys.argv[1:]
    if "--ros-args" in arguments:
        from rclpy.utilities import remove_ros_args
        arguments = remove_ros_args(args=sys.argv)[1:]
    args = parser.parse_args(arguments)
    if args.self_test:
        return run_self_test()
    if args.phase == "slow":
        parser.error("legacy movement calibration is disabled; static and merge remain available")
    if not args.topic.startswith("/"):
        parser.error("--topic must be absolute")
    if not args.cmd_topic.startswith("/"):
        parser.error("--cmd-topic must be absolute")
    if not args.output:
        parser.error("--output is required")

    if args.phase == "merge":
        if args.static_json is None or args.slow_json is None:
            parser.error("merge requires --static-json and --slow-json")
        static_est = load_estimate_from_report(args.static_json)
        slow_est = load_estimate_from_report(args.slow_json)
        merged, comparison = merge_estimates(static_est, slow_est)
        applied = False
        apply_path = None
        if args.apply_yaml is not None:
            apply_yaml(args.apply_yaml, merged)
            applied = True
            apply_path = str(args.apply_yaml.resolve())
        report = {
            "schema": "washbot.protocol5.imu_covariance.merge.v1",
            "generated_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "phase": "merge",
            "result": "PASS",
            "static_json": str(args.static_json),
            "slow_json": str(args.slow_json),
            "final_estimate": merged,
            "comparison": comparison,
            "yaml_snippet": yaml_snippet(merged),
            "applied_yaml": applied,
            "apply_yaml_path": apply_path,
        }
        output = write_json(pathlib.Path(args.output), report)
        print("[PASS] IMU covariance merge")
        print(
            f"  gyro_z static/slow/final="
            f"{comparison['imu_angular_velocity_covariance']['z']['static']}/"
            f"{comparison['imu_angular_velocity_covariance']['z']['slow']}/"
            f"{comparison['imu_angular_velocity_covariance']['z']['final']}"
        )
        print(f"  raised_by_slow={merged['raised_by_slow']}")
        print(f"  evidence={output}")
        if applied:
            print(f"  applied_yaml={apply_path}")
        return 0

    if args.phase == "slow":
        samples, observed, interrupted, motion_meta = collect_samples_slow(
            args.topic,
            args.cmd_topic,
            args.vx,
            args.wz,
            args.forward_sec,
            args.spin_sec,
        )
        min_samples = max(200, args.minimum_samples // 2)
    else:
        samples, observed, interrupted = collect_samples(args.topic, args.duration)
        motion_meta = None
        min_samples = args.minimum_samples

    if len(samples) < min_samples:
        report = {
            "schema": "washbot.protocol5.imu_covariance.v1",
            "phase": args.phase,
            "result": "FAIL",
            "failures": ["minimum_samples"],
            "sample_count": len(samples),
            "observed_duration_sec": observed,
            "interrupted": interrupted,
            "motion": motion_meta,
        }
        write_json(pathlib.Path(args.output), report)
        print(f"[FAIL] samples={len(samples)} < {min_samples}")
        return 1

    estimate = estimate_from_samples(samples)
    applied = False
    apply_path = None
    # Direct apply only for static unless merge; slow alone should not overwrite
    # unless explicitly requested without merge (still allowed).
    if args.apply_yaml is not None and args.phase == "static":
        apply_yaml(args.apply_yaml, estimate)
        applied = True
        apply_path = str(args.apply_yaml.resolve())
    elif args.apply_yaml is not None and args.phase == "slow" and args.static_json:
        static_est = load_estimate_from_report(args.static_json)
        merged, comparison = merge_estimates(static_est, estimate)
        apply_yaml(args.apply_yaml, merged)
        applied = True
        apply_path = str(args.apply_yaml.resolve())
        output = write_json(
            pathlib.Path(args.output),
            {
                "schema": "washbot.protocol5.imu_covariance.slow_merged.v1",
                "generated_at_utc": datetime.datetime.now(
                    datetime.timezone.utc
                ).isoformat(),
                "phase": "slow",
                "result": "FAIL" if interrupted else "PASS",
                "interrupted": interrupted,
                "observed_duration_sec": observed,
                "motion": motion_meta,
                "estimate": estimate,
                "static_json": str(args.static_json),
                "final_estimate": merged,
                "comparison": comparison,
                "yaml_snippet": yaml_snippet(merged),
                "applied_yaml": applied,
                "apply_yaml_path": apply_path,
            },
        )
        print(f"[{'FAIL' if interrupted else 'PASS'}] IMU covariance slow+merge")
        print(f"  samples={estimate['sample_count']} gyro_z_var={estimate['ekf_critical_gyro_z_variance']}")
        print(f"  final_gyro_z={merged['ekf_critical_gyro_z_variance']}")
        print(f"  evidence={output}")
        print(f"  applied_yaml={apply_path}")
        return 0 if not interrupted else 1

    report = {
        "schema": "washbot.protocol5.imu_covariance.v1",
        "generated_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "phase": args.phase,
        "topic": args.topic,
        "result": "FAIL" if interrupted else "PASS",
        "interrupted": interrupted,
        "observed_duration_sec": observed,
        "estimate": estimate,
        "motion": motion_meta,
        "yaml_snippet": yaml_snippet(estimate),
        "applied_yaml": applied,
        "apply_yaml_path": apply_path,
    }
    if interrupted:
        report["failures"] = ["interrupted"]
    output = write_json(pathlib.Path(args.output), report)
    print(f"[{report['result']}] IMU covariance {args.phase}")
    print(
        f"  samples={estimate['sample_count']} "
        f"gyro_z_var={estimate['ekf_critical_gyro_z_variance']}"
    )
    print(f"  floor_applied={estimate['floor_applied']}")
    print(f"  evidence={output}")
    if applied:
        print(f"  applied_yaml={apply_path}")
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
