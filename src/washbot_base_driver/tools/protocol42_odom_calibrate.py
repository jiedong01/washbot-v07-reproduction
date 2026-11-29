#!/usr/bin/env python3
"""Multi-trial Protocol 4.2/4.3 wheel-odometry scale calibration helper.

Read-only on motion: never publishes Twist.

Operator flow (repeat N times):
  1. Choose trial type: straight (纯直行) or spin (纯旋转)
  2. Enter at START → drive → Enter at END
  3. Enter measured distance (m) or yaw (deg)
  4. After enough trials, finish → aggregated calibration report

MCU owns wheel radius / track integration.  This tool only recommends
multipliers for left/right_wheel_radius_um and wheel_track_mm.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import statistics
import sys
import time
from typing import Any, Dict, List, Optional

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from washbot_msgs.msg import BaseState

ODOM_INVALID = 1 << 16
SCHEMA = "washbot.protocol42.odom_calibrate.v2"


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class OdomCalibrateNode(Node):
    def __init__(self) -> None:
        super().__init__("protocol42_odom_calibrate")
        self.latest_base: Optional[Dict[str, Any]] = None
        self.latest_wheel: Optional[Dict[str, Any]] = None
        self.create_subscription(BaseState, "/base/state", self._on_base, 50)
        self.create_subscription(Odometry, "/wheel/odom", self._on_wheel, 50)

    def _on_base(self, message: BaseState) -> None:
        self.latest_base = {
            "stamp_ms": int(message.stamp_ms),
            "x_m": float(message.x_mm) / 1000.0,
            "y_m": float(message.y_mm) / 1000.0,
            "yaw_rad": float(message.yaw_mrad) / 1000.0,
            "left_ticks": int(message.left_ticks),
            "right_ticks": int(message.right_ticks),
            "left_velocity_m_s": float(message.left_velocity_mm_s) / 1000.0,
            "right_velocity_m_s": float(message.right_velocity_mm_s) / 1000.0,
            "status_flags": int(message.status_flags),
            "safety_state": int(message.safety_state),
            "received": time.monotonic(),
        }

    def _on_wheel(self, message: Odometry) -> None:
        q = message.pose.pose.orientation
        self.latest_wheel = {
            "x_m": float(message.pose.pose.position.x),
            "y_m": float(message.pose.pose.position.y),
            "yaw_rad": _yaw_from_quat(q.x, q.y, q.z, q.w),
            "vx_m_s": float(message.twist.twist.linear.x),
            "wz_rad_s": float(message.twist.twist.angular.z),
            "received": time.monotonic(),
        }

    def wait_sample(self, timeout_s: float = 5.0) -> Dict[str, Any]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_base is not None:
                return {
                    "base": dict(self.latest_base),
                    "wheel": dict(self.latest_wheel)
                    if self.latest_wheel is not None
                    else None,
                }
        raise TimeoutError(
            "未在超时内收到 /base/state；请先启动 base_driver（模式12/14.4）。"
        )


def _prompt(message: str) -> str:
    sys.stdout.write(message)
    sys.stdout.flush()
    line = sys.stdin.readline()
    if line == "":
        raise EOFError("输入结束")
    return line.strip()


def _prompt_while_spinning(
    node: OdomCalibrateNode,
    message: str,
    *,
    live: bool = False,
) -> str:
    """Block for operator input while keeping ROS callbacks draining."""
    import select

    sys.stdout.write(message)
    sys.stdout.flush()
    last_live = 0.0
    while True:
        rclpy.spin_once(node, timeout_sec=0.05)
        if live and node.latest_base is not None:
            now = time.monotonic()
            if now - last_live >= 1.0:
                b = node.latest_base
                sys.stdout.write(
                    f"\r直播 x={b['x_m']:+.3f} y={b['y_m']:+.3f} "
                    f"yaw={math.degrees(b['yaw_rad']):+.1f}deg "
                    f"ticks=({b['left_ticks']},{b['right_ticks']})   "
                )
                sys.stdout.flush()
                last_live = now
        if select.select([sys.stdin], [], [], 0.0)[0]:
            line = sys.stdin.readline()
            if live:
                sys.stdout.write("\n")
                sys.stdout.flush()
            if line == "":
                raise EOFError("输入结束")
            return line.strip()


def _prompt_float(message: str) -> float:
    while True:
        text = _prompt(message)
        try:
            return float(text)
        except ValueError:
            print("请输入有效数字。")


def _prompt_choice(message: str, choices: Dict[str, str]) -> str:
    keys = "/".join(choices.keys())
    while True:
        text = _prompt(f"{message} [{keys}]: ").lower()
        if text in choices:
            return text
        print(f"请输入其一：{keys}")


def _delta(start: Dict[str, Any], end: Dict[str, Any]) -> Dict[str, Any]:
    b0 = start["base"]
    b1 = end["base"]
    dx = b1["x_m"] - b0["x_m"]
    dy = b1["y_m"] - b0["y_m"]
    path = math.hypot(dx, dy)
    # MCU yaw_mrad can exceed ±pi; keep raw delta for multi-turn spins.
    dyaw_raw = b1["yaw_rad"] - b0["yaw_rad"]
    dyaw_wrapped = _wrap_pi(dyaw_raw)
    # Prefer raw when it clearly indicates >~100° motion; wrapped would collapse
    # a ~360° turn near the ±pi seam into a tiny angle.
    if abs(dyaw_raw) >= math.radians(100.0):
        dyaw = dyaw_raw
    else:
        dyaw = dyaw_wrapped
    out: Dict[str, Any] = {
        "dx_m": dx,
        "dy_m": dy,
        "path_m": path,
        "dyaw_rad": dyaw,
        "dyaw_deg": math.degrees(dyaw),
        "dyaw_raw_deg": math.degrees(dyaw_raw),
        "dyaw_wrapped_deg": math.degrees(dyaw_wrapped),
        "d_left_ticks": b1["left_ticks"] - b0["left_ticks"],
        "d_right_ticks": b1["right_ticks"] - b0["right_ticks"],
        "odom_invalid_seen": bool(
            (b0["status_flags"] & ODOM_INVALID)
            or (b1["status_flags"] & ODOM_INVALID)
        ),
        "duration_s": b1["received"] - b0["received"],
    }
    if start.get("wheel") and end.get("wheel"):
        w0 = start["wheel"]
        w1 = end["wheel"]
        out["wheel_dx_m"] = w1["x_m"] - w0["x_m"]
        out["wheel_dy_m"] = w1["y_m"] - w0["y_m"]
        out["wheel_path_m"] = math.hypot(out["wheel_dx_m"], out["wheel_dy_m"])
        out["wheel_dyaw_rad"] = _wrap_pi(w1["yaw_rad"] - w0["yaw_rad"])
    return out


def _print_pose(label: str, sample: Dict[str, Any]) -> None:
    b = sample["base"]
    print(
        f"{label}  "
        f"x={b['x_m']:.4f} y={b['y_m']:.4f} "
        f"yaw={math.degrees(b['yaw_rad']):.2f}deg "
        f"ticks=({b['left_ticks']},{b['right_ticks']})"
    )


def _stats(values: List[float]) -> Dict[str, float]:
    if not values:
        return {}
    out = {
        "count": float(len(values)),
        "mean": float(statistics.mean(values)),
        "median": float(statistics.median(values)),
        "min": float(min(values)),
        "max": float(max(values)),
    }
    if len(values) >= 2:
        out["stdev"] = float(statistics.stdev(values))
    else:
        out["stdev"] = 0.0
    return out


def _run_trial(node: OdomCalibrateNode, kind: str, index: int) -> Dict[str, Any]:
    print("")
    print(f"--- 第 {index} 次：{'纯直行' if kind == 'straight' else '纯旋转'} ---")
    print("本工具不发速度；请用【另一终端】键盘开车。")
    print("重要：只按 Enter 打点，不要输入 start/end 文字。")
    print("顺序：先 Enter=START → 再开车 → 停稳后再 Enter=END。")
    _prompt_while_spinning(node, "车停在起点后，只按 Enter 打点 START: ")
    start = node.wait_sample()
    _print_pose("START", start)
    print("现在请去键盘终端开车；这里会直播位姿，停稳后再回这里按 Enter。")
    _prompt_while_spinning(
        node,
        "运动结束并停稳后，只按 Enter 打点 END: ",
        live=True,
    )
    end = node.wait_sample()
    _print_pose("END  ", end)
    delta = _delta(start, end)
    print(
        f"odom  Δx={delta['dx_m']:+.4f} Δy={delta['dy_m']:+.4f} "
        f"path={delta['path_m']:.4f} m  Δyaw={delta['dyaw_deg']:+.2f} deg  "
        f"ticks L/R={delta['d_left_ticks']}/{delta['d_right_ticks']}"
    )
    if abs(delta["path_m"]) < 1e-4 and abs(delta["dyaw_rad"]) < 1e-4:
        print(
            "[提示] START/END 完全相同：多半是还没开车就按了 END，"
            "或开车发生在两次打点之外。请严格按 START→开车→END。"
        )

    trial: Dict[str, Any] = {
        "index": index,
        "kind": kind,
        "start": start,
        "end": end,
        "delta": delta,
    }

    if kind == "straight":
        if abs(delta["path_m"]) < 1e-4:
            raise ValueError("本次 odom 路程接近 0，请重做纯直行。")
        if abs(delta["dyaw_deg"]) > 15.0:
            print(
                f"[警告] 直行时 |Δyaw|={abs(delta['dyaw_deg']):.1f}° 偏大，"
                "尽量少转再测。"
            )
        measured_m = _prompt_float("输入本次卷尺实测距离（米，前进为正，例如 1.000）: ")
        if abs(measured_m) < 1e-4:
            raise ValueError("实测距离不能为 0。")
        # Keep sign: reverse drives give negative measured and negative path.
        scale = measured_m / delta["path_m"]
        # If operator enters unsigned length while path is negative, ask confirm.
        if measured_m > 0 and delta["path_m"] < 0:
            print("[提示] odom path 为负（疑似后退），已按 signed 比值计算。")
        trial["measured_m"] = measured_m
        trial["radius_multiplier"] = scale
        print(
            f"[本次] 直行尺度 scale={scale:.4f}  "
            f"(实测 {measured_m:.4f} m / odom {delta['path_m']:.4f} m)"
        )
    else:
        if abs(delta["dyaw_rad"]) < 1e-4:
            raise ValueError("本次 odom 转角接近 0，请重做纯旋转。")
        if delta["path_m"] > 0.15:
            print(
                f"[警告] 原地转时 path={delta['path_m']:.3f} m 偏大，"
                "尽量绕轴心转再测。"
            )
        measured_deg = _prompt_float(
            "输入本次地标实测转角（度，逆时针为正，一圈约 360 或 -360）: "
        )
        if abs(measured_deg) < 1e-4:
            raise ValueError("实测转角不能为 0。")
        measured_rad = math.radians(measured_deg)
        # Track: larger track → smaller |yaw|. multiplier = |odom|/|measured|.
        track_multiplier = abs(delta["dyaw_rad"] / measured_rad)
        sign_match = (delta["dyaw_rad"] * measured_rad) > 0
        trial["measured_yaw_deg"] = measured_deg
        trial["measured_yaw_rad"] = measured_rad
        trial["track_multiplier"] = track_multiplier
        trial["yaw_sign_match"] = sign_match
        if not sign_match:
            print("[警告] 实测转角符号与 odom 不一致，请核对左右定义。")
        print(
            f"[本次] 轮距尺度 track_mult={track_multiplier:.4f}  "
            f"(odom {delta['dyaw_deg']:+.2f}° / 实测 {measured_deg:+.2f}°)"
        )

    if delta["odom_invalid_seen"]:
        print("[警告] 本段出现 ODOM_INVALID，该次仍会记录但汇总时会标出。")
    return trial


def _aggregate(
    trials: List[Dict[str, Any]],
    nominal_radius_mm: float,
    nominal_track_mm: float,
) -> Dict[str, Any]:
    straight = [t for t in trials if t["kind"] == "straight"]
    spin = [t for t in trials if t["kind"] == "spin"]
    out: Dict[str, Any] = {
        "straight_trial_count": len(straight),
        "spin_trial_count": len(spin),
        "notes": [
            "综合值优先用路程/转角加权（总实测/总odom），并给出 mean/median 供对照。",
            "半径/轮距写在下位机；上位机只换算 BASE_STATE，改完需 MCU 落参并复测。",
        ],
    }

    if straight:
        scales = [float(t["radius_multiplier"]) for t in straight]
        sum_meas = sum(float(t["measured_m"]) for t in straight)
        sum_odom = sum(float(t["delta"]["path_m"]) for t in straight)
        weighted = sum_meas / sum_odom if abs(sum_odom) > 1e-9 else float("nan")
        stats = _stats(scales)
        chosen = weighted
        out["straight"] = {
            "scales": scales,
            "stats": stats,
            "sum_measured_m": sum_meas,
            "sum_odom_path_m": sum_odom,
            "weighted_scale": weighted,
            "chosen_radius_multiplier": chosen,
            "suggested_wheel_radius_mm": nominal_radius_mm * chosen,
            "suggested_wheel_radius_um": int(round(nominal_radius_mm * chosen * 1000.0)),
            "invalid_trials": [
                t["index"] for t in straight if t["delta"]["odom_invalid_seen"]
            ],
        }

    if spin:
        mults = [float(t["track_multiplier"]) for t in spin]
        sum_meas = sum(abs(float(t["measured_yaw_rad"])) for t in spin)
        sum_odom = sum(abs(float(t["delta"]["dyaw_rad"])) for t in spin)
        weighted = sum_odom / sum_meas if abs(sum_meas) > 1e-9 else float("nan")
        stats = _stats(mults)
        chosen = weighted
        out["spin"] = {
            "track_multipliers": mults,
            "stats": stats,
            "sum_abs_measured_yaw_rad": sum_meas,
            "sum_abs_odom_yaw_rad": sum_odom,
            "weighted_track_multiplier": weighted,
            "chosen_track_multiplier": chosen,
            "suggested_wheel_track_mm": int(round(nominal_track_mm * chosen)),
            "sign_mismatch_trials": [
                t["index"] for t in spin if not t.get("yaw_sign_match", True)
            ],
            "invalid_trials": [
                t["index"] for t in spin if t["delta"]["odom_invalid_seen"]
            ],
            "mean_path_m": float(
                statistics.mean(float(t["delta"]["path_m"]) for t in spin)
            ),
            "mean_abs_lateral_m": float(
                statistics.mean(abs(float(t["delta"]["dy_m"])) for t in spin)
            ),
        }

    return out


def _print_summary(agg: Dict[str, Any]) -> None:
    print("")
    print("========== 综合标定 ==========")
    if "straight" in agg:
        s = agg["straight"]
        st = s["stats"]
        print(
            f"直行 n={int(st['count'])}  "
            f"scale mean={st['mean']:.4f} median={st['median']:.4f} "
            f"stdev={st['stdev']:.4f}  weighted={s['weighted_scale']:.4f}"
        )
        print(
            "建议 MCU left/right_wheel_radius_um → "
            f"{s['suggested_wheel_radius_um']}  "
            f"(×{s['chosen_radius_multiplier']:.4f}, "
            f"{s['suggested_wheel_radius_mm']:.2f} mm)"
        )
        if s["invalid_trials"]:
            print(f"  含 ODOM_INVALID 的次数: {s['invalid_trials']}")
    else:
        print("直行：无有效次数（至少 1 次纯直行才能定轮径）。")

    if "spin" in agg:
        s = agg["spin"]
        st = s["stats"]
        print(
            f"旋转 n={int(st['count'])}  "
            f"track_mult mean={st['mean']:.4f} median={st['median']:.4f} "
            f"stdev={st['stdev']:.4f}  weighted={s['weighted_track_multiplier']:.4f}"
        )
        print(
            "建议 MCU wheel_track_mm → "
            f"{s['suggested_wheel_track_mm']}  "
            f"(×{s['chosen_track_multiplier']:.4f})"
        )
        print(
            f"  旋转品质: mean_path={s['mean_path_m']:.3f} m  "
            f"mean_|dy|={s['mean_abs_lateral_m']:.3f} m"
        )
        if s["sign_mismatch_trials"]:
            print(f"  符号不一致次数: {s['sign_mismatch_trials']}")
        if s["invalid_trials"]:
            print(f"  含 ODOM_INVALID 的次数: {s['invalid_trials']}")
    else:
        print("旋转：无有效次数（至少 1 次纯旋转才能定轮距）。")
    print("================================")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Multi-trial wheel-odometry calibration: drive first, then enter "
            "measured distance/angle; finish to aggregate."
        )
    )
    parser.add_argument(
        "--nominal-wheel-radius-mm",
        type=float,
        default=85.0,
        help="Current MCU/assumed wheel radius (mm). Default 85 (170 mm diameter).",
    )
    parser.add_argument(
        "--nominal-track-mm",
        type=float,
        default=310.0,
        help="Current MCU/assumed wheel track (mm). Default 310.",
    )
    parser.add_argument(
        "--min-straight",
        type=int,
        default=1,
        help="Soft reminder: recommended minimum straight trials before finish.",
    )
    parser.add_argument(
        "--min-spin",
        type=int,
        default=1,
        help="Soft reminder: recommended minimum spin trials before finish.",
    )
    parser.add_argument(
        "--output",
        type=pathlib.Path,
        default=None,
        help="JSON report path (written on finish).",
    )
    args = parser.parse_args()

    rclpy.init()
    node = OdomCalibrateNode()
    trials: List[Dict[str, Any]] = []
    report: Dict[str, Any] = {
        "schema": SCHEMA,
        "nominal_wheel_radius_mm": args.nominal_wheel_radius_mm,
        "nominal_track_mm": args.nominal_track_mm,
        "trials": trials,
    }

    try:
        print("等待 /base/state ...")
        node.wait_sample(timeout_s=8.0)
        print("已连接。本工具只记录、不发速度。")
        print(
            "流程：选 straight/spin → START → 开车 → END → 输入实测 → "
            "重复多次 → done 综合标定。"
        )
        print(
            f"建议至少直行 {args.min_straight} 次、旋转 {args.min_spin} 次；"
            "方向可正可负（前进/后退，逆时针/顺时针）。"
        )

        index = 1
        while True:
            n_s = sum(1 for t in trials if t["kind"] == "straight")
            n_r = sum(1 for t in trials if t["kind"] == "spin")
            print("")
            print(f"已记录：直行 {n_s} 次，旋转 {n_r} 次。")
            action = _prompt_choice(
                "下一步",
                {
                    "s": "straight",
                    "r": "spin",
                    "d": "done",
                    "q": "quit",
                    "straight": "straight",
                    "spin": "spin",
                    "done": "done",
                    "quit": "quit",
                },
            )
            # Normalize aliases
            if action in ("s", "straight"):
                kind = "straight"
            elif action in ("r", "spin"):
                kind = "spin"
            elif action in ("d", "done"):
                if n_s < args.min_straight or n_r < args.min_spin:
                    print(
                        f"[提醒] 当前直行 {n_s}/{args.min_straight}，"
                        f"旋转 {n_r}/{args.min_spin}。"
                    )
                    confirm = _prompt("仍要结束并综合标定？[y/N]: ").lower()
                    if confirm not in ("y", "yes"):
                        continue
                if not trials:
                    print("还没有任何有效试验，不能综合。")
                    continue
                break
            else:
                print("已放弃，不写综合结果。")
                return 1

            try:
                trial = _run_trial(node, kind, index)
            except ValueError as exc:
                print(f"[本次作废] {exc}")
                discard = _prompt("回车继续下一试，或输入 q 退出: ").lower()
                if discard == "q":
                    return 1
                continue
            trials.append(trial)
            index += 1
            # Checkpoint after each accepted trial so accidental quit is recoverable.
            if args.output is not None:
                checkpoint = {
                    "schema": SCHEMA,
                    "result": "IN_PROGRESS",
                    "nominal_wheel_radius_mm": args.nominal_wheel_radius_mm,
                    "nominal_track_mm": args.nominal_track_mm,
                    "trials": trials,
                }
                args.output.parent.mkdir(parents=True, exist_ok=True)
                args.output.write_text(
                    json.dumps(checkpoint, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8",
                )
                print(f"[已暂存] {args.output}（当前 {len(trials)} 次，可防误按 q）")

        aggregate = _aggregate(
            trials, args.nominal_wheel_radius_mm, args.nominal_track_mm
        )
        report["aggregate"] = aggregate
        report["result"] = "OK"
        if any(t["delta"]["odom_invalid_seen"] for t in trials):
            report["result"] = "OK_WITH_INVALID_FLAGS"
        _print_summary(aggregate)

        if args.output is not None:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(
                json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            print(f"完整报告: {args.output}")
        else:
            default = pathlib.Path(
                f"/tmp/odom_calib_{time.strftime('%Y%m%d_%H%M%S')}.json"
            )
            default.write_text(
                json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            print(f"完整报告: {default}")
        return 0
    except (TimeoutError, EOFError) as exc:
        print(f"[失败] {exc}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
