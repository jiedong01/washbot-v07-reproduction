#!/usr/bin/env python3
# Copyright 2026 WashBot Project Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Start BD+EKF+trust, record /odom+/wheel/odom until 'q', then save+plot."""

from __future__ import annotations

import argparse
import atexit
import json
import math
import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty
from pathlib import Path
from typing import List, Optional


WS = Path(os.environ.get("WS_DIR", "/home/sunrise/ros2_ws")).resolve()
OUT_DIR = WS / "acceptance" / "protocol5"
BD_EXE = (
    WS
    / "install/washbot_base_driver/lib/washbot_base_driver/base_driver_node"
)
BD_CFG = (
    WS
    / "install/washbot_base_driver/share/washbot_base_driver/config"
    / "base_driver_protocol5.yaml"
)
TRUST_YAML = (
    WS
    / "install/washbot_mapping/share/washbot_mapping/config"
    / "odom_trust_scheduler.yaml"
)


class Stack:
    def __init__(self) -> None:
        self.procs: List[subprocess.Popen] = []
        self._cleaned = False

    def add(self, proc: subprocess.Popen) -> subprocess.Popen:
        self.procs.append(proc)
        return proc

    def cleanup(self) -> None:
        if self._cleaned:
            return
        self._cleaned = True
        for proc in reversed(self.procs):
            if proc.poll() is None:
                proc.send_signal(signal.SIGTERM)
        time.sleep(0.6)
        for proc in reversed(self.procs):
            if proc.poll() is None:
                proc.kill()
        subprocess.run(
            ["pkill", "-f", "/lib/washbot_base_driver/base_driver_node"],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        subprocess.run(
            ["pkill", "-f", "odom_trust_scheduler"],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        subprocess.run(
            ["pkill", "-f", "/lib/robot_localization/ekf_node"],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        subprocess.run(
            ["pkill", "-f", "robot_state_publisher"],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        subprocess.run(
            ["pkill", "-f", "washbot_mapping.launch"],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        subprocess.run(
            ["fuser", "-k", "20001/udp"],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )


STACK = Stack()


def yaw_of(msg) -> float:
    q = msg.pose.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def kill_stale() -> None:
    STACK.cleanup()
    STACK._cleaned = False
    STACK.procs.clear()
    time.sleep(0.8)


def start_stack(max_vx: float, max_wz: float, enable_trust: bool) -> None:
    if not BD_EXE.is_file():
        raise SystemExit(f"missing base_driver: {BD_EXE}")
    log_bd = open("/tmp/odom_manual_traj_bd.log", "w", encoding="utf-8")
    STACK.add(
        subprocess.Popen(
            [
                str(BD_EXE),
                "--ros-args",
                "--params-file",
                str(BD_CFG),
                "-p",
                "protocol_version:='5.0'",
                "-p",
                "transport:=udp",
                "-p",
                "local_ip:=192.168.10.2",
                "-p",
                "mcu_ip:=192.168.10.5",
                "-p",
                "mcu_port:=20001",
                "-p",
                "local_port:=20001",
                "-p",
                "verify_udp_peer:=false",
                "-p",
                "verify_mcu_ip:=true",
                "-p",
                "verify_mcu_port:=true",
                "-p",
                "cmd_topic:=/cmd_vel_real_test",
                "-p",
                "publish_tf:=false",
                "-p",
                "autonomous_mode:=false",
                "-p",
                f"max_vx:={max_vx}",
                "-p",
                f"max_wz:={max_wz}",
                "-p",
                "ultrasonic_timeout_ms:=200",
                "-p",
                "imu_stale_threshold_ms:=200",
                "-p",
                "device_info_timeout_ms:=3000",
                "-p",
                "device_info_required_capability_mask:=9",
            ],
            stdout=log_bd,
            stderr=subprocess.STDOUT,
        )
    )
    time.sleep(4.0)
    if STACK.procs[-1].poll() is not None:
        raise SystemExit("base_driver exited; see /tmp/odom_manual_traj_bd.log")

    log_launch = open("/tmp/odom_manual_traj_launch.log", "w", encoding="utf-8")
    STACK.add(
        subprocess.Popen(
            [
                "ros2",
                "launch",
                "washbot_bringup",
                "washbot_mapping.launch.py",
                "protocol_profile:=5.0",
                "start_ekf:=true",
                f"enable_odom_trust:={'true' if enable_trust else 'false'}",
                "start_protocol5_task_coordinator:=false",
                "start_lidar:=false",
                "start_slam:=false",
                "rviz:=false",
            ],
            stdout=log_launch,
            stderr=subprocess.STDOUT,
        )
    )
    time.sleep(4.0)
    if enable_trust:
        subprocess.run(
            ["pkill", "-f", "odom_trust_scheduler"],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        time.sleep(0.3)
        log_sched = open(
            "/tmp/odom_manual_traj_sched.log", "w", encoding="utf-8"
        )
        STACK.add(
            subprocess.Popen(
                [
                    "ros2",
                    "run",
                    "washbot_mapping",
                    "odom_trust_scheduler",
                    "--ros-args",
                    "--params-file",
                    str(TRUST_YAML),
                    "-p",
                    "cmd_topic:=/cmd_vel_real_test",
                ],
                stdout=log_sched,
                stderr=subprocess.STDOUT,
            )
        )
        time.sleep(1.0)


def save_plot(payload: dict, png: Path) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as exc:  # noqa: BLE001
        print(f"[warn] plot skipped: {exc}")
        return

    def thin(pts, min_dist=0.008, min_yaw=0.02):
        if not pts:
            return []
        out = [pts[0]]
        for p in pts[1:]:
            q = out[-1]
            if (
                math.hypot(p["x"] - q["x"], p["y"] - q["y"]) >= min_dist
                or abs(p["yaw"] - q["yaw"]) >= min_yaw
            ):
                out.append(p)
        if out[-1] is not pts[-1]:
            out.append(pts[-1])
        return out

    def relative(pts):
        if not pts:
            return []
        x0, y0, yaw0 = pts[0]["x"], pts[0]["y"], pts[0]["yaw"]
        c, s = math.cos(-yaw0), math.sin(-yaw0)
        out = []
        for p in pts:
            dx, dy = p["x"] - x0, p["y"] - y0
            yaw = p["yaw"] - yaw0
            while yaw > math.pi:
                yaw -= 2 * math.pi
            while yaw < -math.pi:
                yaw += 2 * math.pi
            out.append(
                {
                    "t": p["t"] - pts[0]["t"],
                    "x": c * dx - s * dy,
                    "y": s * dx + c * dy,
                    "yaw": yaw,
                }
            )
        return out

    def trim(pts, eps=0.015):
        idx = [
            i
            for i, p in enumerate(pts)
            if abs(p.get("vx", 0.0)) + abs(p.get("wz", 0.0)) > eps
        ]
        if not idx:
            return pts
        return pts[idx[0] : idx[-1] + 1]

    fr = relative(thin(trim(payload.get("filtered_odom") or [])))
    wr = relative(thin(trim(payload.get("wheel_odom") or [])))
    fig, axes = plt.subplots(1, 2, figsize=(12, 5.5))
    ax = axes[0]
    if fr:
        ax.plot(
            [p["x"] for p in fr],
            [p["y"] for p in fr],
            "-",
            color="#1f77b4",
            lw=2,
            label="/odom EKF+IMU",
        )
        ax.scatter([0], [0], c="#2ca02c", s=70, zorder=5, label="start")
        ax.scatter(
            [fr[-1]["x"]],
            [fr[-1]["y"]],
            c="#d62728",
            s=70,
            zorder=5,
            label="EKF end",
        )
    if wr:
        ax.plot(
            [p["x"] for p in wr],
            [p["y"] for p in wr],
            "--",
            color="#ff7f0e",
            lw=1.5,
            label="/wheel/odom",
        )
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Origin-aligned XY")
    ax.legend(fontsize=8)
    ax2 = axes[1]
    if fr:
        ax2.plot(
            [p["t"] for p in fr],
            [p["yaw"] for p in fr],
            color="#1f77b4",
            label="/odom yaw",
        )
    if wr:
        ax2.plot(
            [p["t"] for p in wr],
            [p["yaw"] for p in wr],
            "--",
            color="#ff7f0e",
            label="/wheel yaw",
        )
    ax2.set_xlabel("t (s)")
    ax2.set_ylabel("yaw (rad)")
    ax2.set_title("Relative yaw vs time")
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8)
    fig.suptitle("Manual odom trajectory")
    fig.tight_layout()
    fig.savefig(png, dpi=140)
    plt.close(fig)
    print(f"[ok] plot -> {png}")


def run(args: argparse.Namespace) -> int:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_msgs.msg import UInt8, UInt64
    from washbot_msgs.msg import BaseLinkState, SystemState

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    try:
        OUT_DIR.chmod(0o700)
    except OSError:
        pass
    ts = time.strftime("%Y%m%d_%H%M%S")
    out_json = OUT_DIR / f"odom_traj_manual_{ts}.json"
    out_png = OUT_DIR / f"odom_traj_manual_{ts}_aligned.png"

    atexit.register(STACK.cleanup)
    kill_stale()
    print("[..] starting BD + EKF" + (" + trust" if args.trust else ""))
    start_stack(args.max_vx, args.max_wz, args.trust)

    class Recorder(Node):
        def __init__(self) -> None:
            super().__init__("record_odom_manual_traj")
            self.link: Optional[BaseLinkState] = None
            self.system: Optional[SystemState] = None
            self.filtered: List[dict] = []
            self.wheel: List[dict] = []
            self.regimes: List[dict] = []
            self.t0: Optional[float] = None
            self.rearmed = False
            self.create_subscription(
                BaseLinkState, "/base/link_state", self.on_link, 10
            )
            self.create_subscription(
                SystemState, "/base/system_state", self.on_sys, 10
            )
            self.create_subscription(Odometry, "/odom", self.on_filt, 50)
            self.create_subscription(Odometry, "/wheel/odom", self.on_wheel, 50)
            if args.trust:
                self.create_subscription(
                    UInt8, "/odom_trust/state", self.on_reg, 10
                )
            self.cmd = self.create_publisher(Twist, "/cmd_vel_real_test", 10)
            self.rearm = self.create_publisher(
                UInt64, "/base/communication_rearm_ack", 10
            )
            self.mode = self.create_publisher(UInt8, "/base/mode_command", 10)
            self.create_timer(0.2, self.keep_mode)

        def now(self) -> float:
            if self.t0 is None:
                self.t0 = time.time()
            return time.time() - self.t0

        def on_link(self, msg: BaseLinkState) -> None:
            self.link = msg

        def on_sys(self, msg: SystemState) -> None:
            self.system = msg

        def on_filt(self, msg: Odometry) -> None:
            self.filtered.append(
                {
                    "t": self.now(),
                    "x": float(msg.pose.pose.position.x),
                    "y": float(msg.pose.pose.position.y),
                    "yaw": float(yaw_of(msg)),
                    "vx": float(msg.twist.twist.linear.x),
                    "wz": float(msg.twist.twist.angular.z),
                }
            )

        def on_wheel(self, msg: Odometry) -> None:
            self.wheel.append(
                {
                    "t": self.now(),
                    "x": float(msg.pose.pose.position.x),
                    "y": float(msg.pose.pose.position.y),
                    "yaw": float(yaw_of(msg)),
                    "vx": float(msg.twist.twist.linear.x),
                    "wz": float(msg.twist.twist.angular.z),
                }
            )

        def on_reg(self, msg: UInt8) -> None:
            names = {0: "STEADY", 1: "MANEUVER", 2: "BUMP"}
            self.regimes.append(
                {
                    "t": self.now(),
                    "regime": names.get(int(msg.data), str(msg.data)),
                }
            )

        def keep_mode(self) -> None:
            if self.link is None:
                return
            if self.link.communication_rearm_required and not self.rearmed:
                ack = UInt64()
                ack.data = int(self.link.command_generation)
                self.rearm.publish(ack)
                self.rearmed = True
                self.get_logger().info(f"rearm gen={ack.data}")
                return
            if self.rearmed and self.link.communication_rearm_required:
                self.rearmed = False
            mode = UInt8()
            mode.data = 1
            self.mode.publish(mode)

    rclpy.init()
    node = Recorder()
    # wait mode RUNNING
    deadline = time.time() + 20.0
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if (
            node.system
            and node.system.mode == 1
            and node.system.state == 2
            and node.link
            and not node.link.communication_rearm_required
        ):
            break
    else:
        STACK.cleanup()
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit("timeout waiting MANUAL_MAPPING RUNNING")

    node.filtered.clear()
    node.wheel.clear()
    node.regimes.clear()
    node.t0 = None

    speed = {"vx": min(0.12, args.max_vx), "wz": min(0.25, args.max_wz)}
    drive = {"vx": 0.0, "wz": 0.0, "last_cmd_mono": 0.0}
    deadman_sec = 0.35

    print("")
    print("=== RECORDING + KEYBOARD DRIVE (this terminal) ===")
    print(f"output: {out_json}")
    print("keys:")
    print("  i         forward")
    print("  j / l     turn left / right")
    print("  u / o     forward+left / forward+right")
    print("  k / space stop")
    print("  w / x     +/- linear speed")
    print("  e / c     +/- angular speed")
    print("  q         quit: save + plot + teardown")
    print("  (hold keys; auto-stop if no key for 0.35s)")
    print("  note: reverse (,) is Host-blocked on Protocol 5")
    print(
        f"speed now: vx={speed['vx']:.2f} m/s  wz={speed['wz']:.2f} rad/s "
        f"(BD clamp max_vx={args.max_vx} max_wz={args.max_wz})"
    )
    print("=================================================")

    stopping = {"flag": False, "reason": ""}

    def _handle_sig(_signum, _frame) -> None:
        stopping["flag"] = True
        stopping["reason"] = "signal"

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    stdin_fd = None
    old_term = None
    if sys.stdin.isatty():
        stdin_fd = sys.stdin.fileno()
        old_term = termios.tcgetattr(stdin_fd)
        tty.setcbreak(stdin_fd)
    else:
        print(
            "[warn] stdin is not a TTY; keyboard drive disabled. "
            "Use another terminal teleop, then Ctrl+C here to stop."
        )

    def _apply_key(ch: str) -> Optional[str]:
        """Update drive command from one key. Return 'quit' to stop."""
        if ch in ("q", "Q"):
            return "quit"
        if ch in ("w", "W"):
            speed["vx"] = min(args.max_vx, speed["vx"] * 1.1)
            print(f"\rvx={speed['vx']:.2f} wz={speed['wz']:.2f}   ", end="", flush=True)
            return None
        if ch in ("x", "X"):
            speed["vx"] = max(0.02, speed["vx"] * 0.9)
            print(f"\rvx={speed['vx']:.2f} wz={speed['wz']:.2f}   ", end="", flush=True)
            return None
        if ch in ("e", "E"):
            speed["wz"] = min(args.max_wz, speed["wz"] * 1.1)
            print(f"\rvx={speed['vx']:.2f} wz={speed['wz']:.2f}   ", end="", flush=True)
            return None
        if ch in ("c", "C"):
            speed["wz"] = max(0.05, speed["wz"] * 0.9)
            print(f"\rvx={speed['vx']:.2f} wz={speed['wz']:.2f}   ", end="", flush=True)
            return None
        if ch in ("k", "K", " ", "\r", "\n"):
            drive["vx"] = 0.0
            drive["wz"] = 0.0
            drive["last_cmd_mono"] = time.monotonic()
            return None
        if ch == ",":
            print(
                "\n[warn] reverse blocked by Protocol 5 Host Interlock; "
                "turn 180 then press i",
                flush=True,
            )
            drive["vx"] = 0.0
            drive["wz"] = 0.0
            drive["last_cmd_mono"] = time.monotonic()
            return None
        # motion map (teleop_twist_keyboard layout)
        table = {
            "i": (1.0, 0.0),
            "u": (1.0, 1.0),
            "o": (1.0, -1.0),
            "j": (0.0, 1.0),
            "l": (0.0, -1.0),
            "m": (-1.0, 1.0),
            ".": (-1.0, -1.0),
        }
        if ch not in table:
            return None
        mx, mz = table[ch]
        if mx < 0:
            print(
                "\n[warn] reverse component blocked; use i/j/l only",
                flush=True,
            )
            mx = 0.0
        drive["vx"] = mx * speed["vx"]
        drive["wz"] = mz * speed["wz"]
        drive["last_cmd_mono"] = time.monotonic()
        return None

    def _poll_keys() -> Optional[str]:
        if stdin_fd is None:
            return None
        while True:
            ready, _, _ = select.select([sys.stdin], [], [], 0)
            if not ready:
                return None
            ch = sys.stdin.read(1)
            result = _apply_key(ch)
            if result == "quit":
                return "quit"

    try:
        while not stopping["flag"]:
            if _poll_keys() == "quit":
                stopping["flag"] = True
                stopping["reason"] = "q"
                print("\n[ok] quit key 'q' received")
                break
            now = time.monotonic()
            tw = Twist()
            if now - drive["last_cmd_mono"] <= deadman_sec:
                tw.linear.x = float(drive["vx"])
                tw.angular.z = float(drive["wz"])
            else:
                drive["vx"] = 0.0
                drive["wz"] = 0.0
            node.cmd.publish(tw)
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        if stdin_fd is not None and old_term is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_term)
        for _ in range(12):
            node.cmd.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.02)
        stop_note = (
            "q key stopped recorder"
            if stopping.get("reason") == "q"
            else "signal stopped recorder"
        )
        payload = {
            "schema": "washbot.protocol5.odom_traj_manual.v1",
            "imu_fused": True,
            "trust_enabled": bool(args.trust),
            "note": (
                f"{stop_note}; EKF /odom = wheel + IMU gyro_z; "
                "Protocol5 host blocks vx<0; inline keyboard drive"
            ),
            "duration_sec": None
            if node.t0 is None
            else time.time() - node.t0,
            "filtered_odom": node.filtered,
            "wheel_odom": node.wheel,
            "regimes": node.regimes,
            "counts": {
                "filtered": len(node.filtered),
                "wheel": len(node.wheel),
                "regimes": len(node.regimes),
            },
        }
        out_json.write_text(
            json.dumps(payload, ensure_ascii=False) + "\n", encoding="utf-8"
        )
        print(
            f"[ok] saved {out_json} "
            f"filtered={len(node.filtered)} wheel={len(node.wheel)}"
        )
        if args.plot:
            save_plot(payload, out_png)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        STACK.cleanup()
        print("[ok] stack stopped")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=(
            "Start P5 BD+EKF(+trust), record odom until 'q', then save/plot"
        )
    )
    p.add_argument("--max-vx", type=float, default=0.20)
    p.add_argument("--max-wz", type=float, default=0.40)
    p.add_argument(
        "--no-trust",
        action="store_true",
        help="bypass odom_trust_scheduler (EKF uses raw topics)",
    )
    p.add_argument(
        "--no-plot",
        action="store_true",
        help="skip matplotlib PNG on stop",
    )
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    args.trust = not args.no_trust
    args.plot = not args.no_plot
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
