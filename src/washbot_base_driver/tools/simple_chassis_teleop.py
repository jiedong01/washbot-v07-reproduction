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

"""Simple Protocol 5 chassis keyboard (WASD tap-to-accumulate, no ultrasonic gate).

Starts or reuses base_driver on /cmd_vel_real_test, keeps MANUAL_MAPPING
(mode=1) + communication rearm. Each WASD tap adds a speed step; keys do not
need to be held. Does not subscribe ultrasonic, does not zero-gate, does not
start EKF/mapping.
"""

from __future__ import annotations

import argparse
import atexit
import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty
from pathlib import Path
from typing import List, Optional, Tuple


WS = Path(os.environ.get("WS_DIR", "/home/sunrise/ros2_ws")).resolve()
BD_EXE = (
    WS
    / "install/washbot_base_driver/lib/washbot_base_driver/base_driver_node"
)
BD_CFG = (
    WS
    / "install/washbot_base_driver/share/washbot_base_driver/config"
    / "base_driver_protocol5.yaml"
)
BD_MOTION_ONLY_CFG = (
    WS
    / "install/washbot_base_driver/share/washbot_base_driver/config"
    / "base_driver_motion_only.yaml"
)


class DriverStack:
    def __init__(self) -> None:
        self.procs: List[subprocess.Popen] = []
        self._cleaned = False
        self.started_bd = False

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
        time.sleep(0.5)
        for proc in reversed(self.procs):
            if proc.poll() is None:
                proc.kill()
        if self.started_bd:
            subprocess.run(
                ["pkill", "-f", "/lib/washbot_base_driver/base_driver_node"],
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


STACK = DriverStack()


def apply_wasd_tap(
    vx: float,
    wz: float,
    key: str,
    step_vx: float,
    step_wz: float,
    max_vx: float,
    max_wz: float,
) -> Tuple[float, float, Optional[str]]:
    """Apply one WASD tap. Reverse is clamped at 0 (Protocol 5 Host)."""
    if key in ("q", "Q"):
        return vx, wz, "quit"
    if key in ("k", "K", " ", "\r", "\n"):
        return 0.0, 0.0, None
    ch = key.lower()
    if ch == "w":
        vx = min(max_vx, vx + step_vx)
    elif ch == "s":
        vx = max(0.0, vx - step_vx)
    elif ch == "a":
        wz = min(max_wz, wz + step_wz)
    elif ch == "d":
        wz = max(-max_wz, wz - step_wz)
    return vx, wz, None


def base_driver_node_present() -> bool:
    # Prefer rclpy graph (ros2 CLI --no-daemon often false-negatives under load).
    try:
        import rclpy
        from rclpy.node import Node

        rclpy.init(args=None)
        node = Node("washbot_probe_base_driver")
        try:
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                names = {
                    f"{ns.rstrip('/')}/{name}".replace("//", "/")
                    if ns and ns != "/"
                    else f"/{name}"
                    for name, ns in node.get_node_names_and_namespaces()
                }
                if "/base_driver_node" in names or "base_driver_node" in names:
                    return True
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    except Exception:
        pass
    try:
        out = subprocess.check_output(
            ["ros2", "node", "list", "--no-daemon"],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=8,
        )
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired, OSError):
        return False
    return any(
        line.strip() in ("/base_driver_node", "base_driver_node")
        for line in out.splitlines()
    )


def start_base_driver(max_vx: float, max_wz: float, log_path: Path) -> None:
    if not BD_EXE.is_file():
        raise SystemExit(f"missing base_driver: {BD_EXE}")
    if not BD_CFG.is_file():
        raise SystemExit(f"missing base_driver config: {BD_CFG}")
    if not BD_MOTION_ONLY_CFG.is_file():
        raise SystemExit(f"missing motion_only overlay: {BD_MOTION_ONLY_CFG}")
    log_bd = open(log_path, "w", encoding="utf-8")
    STACK.add(
        subprocess.Popen(
            [
                str(BD_EXE),
                "--ros-args",
                "--params-file",
                str(BD_CFG),
                "--params-file",
                str(BD_MOTION_ONLY_CFG),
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
                "active_brake_on_stop:=false",
                "-p",
                "cmd_timeout_ms:=250",
            ],
            stdout=log_bd,
            stderr=subprocess.STDOUT,
        )
    )
    STACK.started_bd = True
    time.sleep(4.0)
    if STACK.procs[-1].poll() is not None:
        raise SystemExit(f"base_driver exited; see {log_path}")


def run(args: argparse.Namespace) -> int:
    import math

    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_msgs.msg import UInt8, UInt64
    from std_srvs.srv import Trigger
    from washbot_msgs.msg import BaseLinkState, BaseState, SystemState

    atexit.register(STACK.cleanup)

    log_dir = Path(os.environ.get("RUN_DIR", "/tmp"))
    log_dir.mkdir(parents=True, exist_ok=True)
    bd_log = log_dir / "simple_chassis_bd.log"
    auto_interval = float(args.auto_capture_interval_m)
    capture_dwell = float(args.capture_hold_dwell_sec)
    capture_service = str(args.capture_service)
    capture_retry_sec = 1.0
    capture_max_fails = 3

    reuse = not args.force_restart_driver
    require_existing = args.require_existing_driver or (
        os.environ.get("WASHBOT_TELEOP_REQUIRE_EXISTING", "") == "1"
    )
    if reuse and base_driver_node_present():
        print("[ok] reusing existing /base_driver_node")
    elif require_existing:
        raise SystemExit(
            "[拒绝] 需要已有 /base_driver_node（菜单47已起底盘）；"
            "ros2 node list 未发现节点，请查 DOMAIN/底盘是否退出"
        )
    else:
        if reuse:
            print("[..] /base_driver_node not found; starting BD (record-script params)")
        else:
            print("[..] --force-restart-driver: starting BD")
        start_base_driver(args.max_vx, args.max_wz, bd_log)

    class ChassisNode(Node):
        def __init__(self) -> None:
            super().__init__("simple_chassis_teleop")
            self.link: Optional[BaseLinkState] = None
            self.system: Optional[SystemState] = None
            self.base: Optional[BaseState] = None
            self.diag: dict = {}
            self.rearmed = False
            self.path_m = 0.0
            self._last_xy: Optional[tuple] = None
            self.capture_hold = False
            self._capture_hold_since: Optional[float] = None
            self._capture_next_try_at = 0.0
            self._capture_inflight = False
            self._capture_fail_streak = 0
            self._capture_ok_count = 0
            self.create_subscription(
                BaseLinkState, "/base/link_state", self.on_link, 10
            )
            self.create_subscription(
                SystemState, "/base/system_state", self.on_sys, 10
            )
            self.create_subscription(BaseState, "/base/state", self.on_base, 10)
            self.create_subscription(
                DiagnosticArray, "/diagnostics", self.on_diag, 10
            )
            self.cmd = self.create_publisher(Twist, "/cmd_vel_real_test", 10)
            self.rearm = self.create_publisher(
                UInt64, "/base/communication_rearm_ack", 10
            )
            self.mode = self.create_publisher(UInt8, "/base/mode_command", 10)
            self.create_timer(0.2, self.keep_mode)
            self.capture_client = None
            if auto_interval > 0.0:
                self.create_subscription(Odometry, "/odom", self.on_odom, 30)
                self.capture_client = self.create_client(
                    Trigger, capture_service
                )

        def on_link(self, msg: BaseLinkState) -> None:
            self.link = msg

        def on_sys(self, msg: SystemState) -> None:
            self.system = msg

        def on_base(self, msg: BaseState) -> None:
            self.base = msg

        def on_odom(self, msg: Odometry) -> None:
            x = float(msg.pose.pose.position.x)
            y = float(msg.pose.pose.position.y)
            if self._last_xy is not None and not self.capture_hold:
                dx = x - self._last_xy[0]
                dy = y - self._last_xy[1]
                self.path_m += math.hypot(dx, dy)
            self._last_xy = (x, y)

        def on_diag(self, msg: DiagnosticArray) -> None:
            for status in msg.status:
                if "mode_camera_echo" not in status.name and \
                        "protocol5/communication" not in status.name:
                    continue
                for kv in status.values:
                    self.diag[kv.key] = kv.value

        def mode_echo_ok(self) -> bool:
            echo = str(self.diag.get("mode_echo_matches", "")).lower()
            has_req = str(self.diag.get("mode_has_request", "")).lower()
            return echo in ("true", "1") and has_req in ("true", "1", "")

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

        def begin_capture_hold(self) -> None:
            self.capture_hold = True
            self._capture_hold_since = time.monotonic()
            self._capture_next_try_at = (
                self._capture_hold_since + capture_dwell
            )
            self._capture_inflight = False

        def end_capture_hold(self, *, consumed_m: bool) -> None:
            if consumed_m and auto_interval > 0.0:
                self.path_m = max(0.0, self.path_m - auto_interval)
            self.capture_hold = False
            self._capture_hold_since = None
            self._capture_inflight = False

        def maybe_request_capture(self) -> None:
            if auto_interval <= 0.0 or self.capture_client is None:
                return
            if not self.capture_hold or self._capture_inflight:
                return
            now = time.monotonic()
            if now < self._capture_next_try_at:
                return
            if not self.capture_client.service_is_ready():
                self._capture_next_try_at = now + capture_retry_sec
                print(
                    f"\n[capture] service not ready: {capture_service}",
                    flush=True,
                )
                return
            self._capture_inflight = True
            future = self.capture_client.call_async(Trigger.Request())
            future.add_done_callback(self._on_capture_done)
            print(
                f"\n[capture] calling {capture_service} "
                f"(path={self.path_m:.2f}m ok={self._capture_ok_count})",
                flush=True,
            )

        def _on_capture_done(self, future) -> None:
            self._capture_inflight = False
            try:
                response = future.result()
            except Exception as exc:  # noqa: BLE001
                self._capture_fail_streak += 1
                self._capture_next_try_at = time.monotonic() + capture_retry_sec
                print(f"\n[capture] exception: {exc}", flush=True)
                if self._capture_fail_streak >= capture_max_fails:
                    print(
                        "\n[capture] giving up this segment after "
                        f"{capture_max_fails} fails",
                        flush=True,
                    )
                    self._capture_fail_streak = 0
                    self.end_capture_hold(consumed_m=True)
                return
            if response is not None and bool(response.success):
                self._capture_ok_count += 1
                self._capture_fail_streak = 0
                print(
                    f"\n[capture] OK #{self._capture_ok_count}: "
                    f"{response.message}",
                    flush=True,
                )
                self.end_capture_hold(consumed_m=True)
                return
            message = getattr(response, "message", "<no response>")
            self._capture_fail_streak += 1
            self._capture_next_try_at = time.monotonic() + capture_retry_sec
            print(f"\n[capture] FAIL: {message}", flush=True)
            if self._capture_fail_streak >= capture_max_fails:
                print(
                    "\n[capture] skipping segment after "
                    f"{capture_max_fails} fails",
                    flush=True,
                )
                self._capture_fail_streak = 0
                self.end_capture_hold(consumed_m=True)

    rclpy.init()
    node = ChassisNode()

    deadline = time.time() + float(args.wait_mode_sec)
    print(
        f"[..] waiting MANUAL_MAPPING RUNNING + mode echo + motion_allowed "
        f"up to {args.wait_mode_sec:.0f}s…"
    )
    last_status_print = 0.0
    sys_link_ok_since: Optional[float] = None
    while time.time() < deadline:
        node.cmd.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.05)
        sys_ok = (
            node.system is not None
            and node.system.mode == 1
            # MCU often stays Paused(3) until first non-zero twist; Running(2)
            # is ideal but motion_allowed+mode=1 is enough for keyboard.
            and node.system.state in (2, 3)
        )
        link_ok = (
            node.link is not None
            and not node.link.communication_rearm_required
            and bool(node.link.communication_ready)
        )
        twist_ok = (
            node.link is not None
            and not node.link.fresh_twist_required
            and bool(node.link.motion_allowed)
        )
        echo_ok = node.mode_echo_ok()
        now = time.monotonic()
        if now - last_status_print >= 1.0:
            last_status_print = now
            print(
                f"  .. sys={'OK' if sys_ok else 'WAIT'} "
                f"link={'OK' if link_ok else 'WAIT'} "
                f"twist={'OK' if twist_ok else 'WAIT'} "
                f"mode_echo={'OK' if echo_ok else 'WAIT'} "
                f"diag_echo={node.diag.get('mode_echo_matches', '?')} "
                f"blocked={node.diag.get('host_ultrasonic_blocked_commands', '?')}",
                flush=True,
            )
        if sys_ok and link_ok and twist_ok and echo_ok:
            break
        if sys_ok and link_ok and twist_ok:
            if sys_link_ok_since is None:
                sys_link_ok_since = time.time()
            elif time.time() - sys_link_ok_since >= 5.0:
                print(
                    "[warn] mode_echo 未在诊断中确认，仍继续；"
                    "若车不动请看 HUD 的 motion_allowed/us_blocked/obs_cm",
                    flush=True,
                )
                break
        else:
            sys_link_ok_since = None
    else:
        detail = (
            f"mode={getattr(node.system, 'mode', None)} "
            f"state={getattr(node.system, 'state', None)} "
            f"rearm={getattr(node.link, 'communication_rearm_required', None)} "
            f"fresh_twist={getattr(node.link, 'fresh_twist_required', None)} "
            f"motion_allowed={getattr(node.link, 'motion_allowed', None)} "
            f"mode_echo={node.diag.get('mode_echo_matches', '?')}"
        )
        STACK.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        raise SystemExit(f"timeout waiting motion-ready ({detail})")

    print(
        f"[ok] ready: motion_allowed={node.link.motion_allowed} "
        f"mode_echo={node.diag.get('mode_echo_matches')} "
        f"sys_mode={node.system.mode} state={node.system.state}"
    )

    if args.self_test:
        print("[self-test] publishing vx=0.08 for 2.0s …")
        t_end = time.time() + 2.0
        saw_velocity_mode = False
        max_cmd_mm = 0
        max_applied_mm = 0
        while time.time() < t_end:
            tw = Twist()
            tw.linear.x = 0.08
            node.cmd.publish(tw)
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.link is not None and int(node.link.observed_control_mode) == 1:
                saw_velocity_mode = True
            if node.base is not None:
                max_cmd_mm = max(max_cmd_mm, abs(int(node.base.vx_command_mm_s)))
                max_applied_mm = max(
                    max_applied_mm, abs(int(node.base.vx_applied_mm_s))
                )
        for _ in range(20):
            node.cmd.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.02)
        blocked = node.diag.get("host_ultrasonic_blocked_commands", "?")
        print(
            f"[self-test] obs_velocity_mode={saw_velocity_mode} "
            f"max_vx_command_mm_s={max_cmd_mm} "
            f"max_vx_applied_mm_s={max_applied_mm} "
            f"us_blocked={blocked} "
            f"motion_allowed={getattr(node.link, 'motion_allowed', None)}"
        )
        ok = saw_velocity_mode or max_cmd_mm >= 50 or max_applied_mm >= 30
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        STACK.cleanup()
        if ok:
            print("[self-test] PASS")
            return 0
        print("[self-test] FAIL (BD did not enter velocity / no cmd echo)")
        return 1

    step_vx = max(0.0, float(args.vx_step))
    step_wz = max(0.0, float(args.wz_step))
    drive = {"vx": 0.0, "wz": 0.0}

    print("")
    print("=== SIMPLE CHASSIS TELEOP (WASD tap, no ultrasonic gate) ===")
    print("topic: /cmd_vel_real_test   mode: MANUAL_MAPPING(1)")
    print("keys (tap to accumulate; release keeps current speed):")
    print("  w         vx += step   前进")
    print("  s         vx -= step   减速（到 0 为止，禁止倒车）")
    print("  a / d     wz += / -= step   左转 / 右转")
    print("  k / space stop")
    print("  q         quit")
    print("  note: Protocol 5 Host blocks reverse; S never goes below 0")
    if auto_interval > 0.0:
        print(
            f"  auto-capture: every {auto_interval:.2f}m → short stop → "
            f"{capture_service} (dwell {capture_dwell:.1f}s)"
        )
    print(
        f"step: vx={step_vx:.2f} m/s  wz={step_wz:.2f} rad/s "
        f"(clamp max_vx={args.max_vx} max_wz={args.max_wz})"
    )
    print("==================================================")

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
        print("[warn] stdin is not a TTY; keyboard disabled. Ctrl+C to exit.")

    def _hud(prefix: str = "cmd") -> None:
        ma = getattr(node.link, "motion_allowed", None)
        obs = getattr(node.link, "observed_control_mode", None)
        blocked = node.diag.get("host_ultrasonic_blocked_commands", "?")
        b = node.base
        if b is not None:
            base_s = (
                f"app={b.vx_applied_mm_s} act={b.vx_actual_mm_s} "
                f"tickL={b.left_ticks} fl=0x{b.status_flags:x}"
            )
        else:
            base_s = "base=?"
        hold = " HOLD" if node.capture_hold else ""
        print(
            f"\r{prefix}{hold} vx={drive['vx']:+.2f} wz={drive['wz']:+.2f} "
            f"step=({step_vx:.2f},{step_wz:.2f}) "
            f"max=({args.max_vx:.2f},{args.max_wz:.2f}) "
            f"path={node.path_m:.2f}m cap={node._capture_ok_count} "
            f"motion_allowed={ma} obs_cm={obs} us_blocked={blocked} "
            f"{base_s}   ",
            end="",
            flush=True,
        )

    def _apply_key(ch: str) -> Optional[str]:
        vx, wz, action = apply_wasd_tap(
            drive["vx"],
            drive["wz"],
            ch,
            step_vx,
            step_wz,
            float(args.max_vx),
            float(args.max_wz),
        )
        if action == "quit":
            return "quit"
        if node.capture_hold:
            return None
        if vx == drive["vx"] and wz == drive["wz"]:
            return None
        drive["vx"] = vx
        drive["wz"] = wz
        prefix = "stop" if vx == 0.0 and wz == 0.0 else "drive"
        _hud(prefix)
        return None

    def _poll_keys() -> Optional[str]:
        if stdin_fd is None:
            return None
        while True:
            ready, _, _ = select.select([sys.stdin], [], [], 0)
            if not ready:
                return None
            ch = sys.stdin.read(1)
            if _apply_key(ch) == "quit":
                return "quit"

    last_hud = 0.0
    try:
        while not stopping["flag"]:
            if _poll_keys() == "quit":
                stopping["flag"] = True
                stopping["reason"] = "q"
                print("\n[ok] quit key 'q' received")
                break
            now = time.monotonic()
            if (
                auto_interval > 0.0
                and not node.capture_hold
                and node.path_m >= auto_interval
            ):
                drive["vx"] = 0.0
                drive["wz"] = 0.0
                node.begin_capture_hold()
                print(
                    f"\n[capture] hold: path={node.path_m:.2f}m "
                    f">= {auto_interval:.2f}m",
                    flush=True,
                )
            tw = Twist()
            if node.capture_hold:
                node.maybe_request_capture()
            else:
                tw.linear.x = float(drive["vx"])
                tw.angular.z = float(drive["wz"])
            node.cmd.publish(tw)
            rclpy.spin_once(node, timeout_sec=0.05)
            if now - last_hud >= 0.5:
                last_hud = now
                _hud("hold" if node.capture_hold else "cmd")
    finally:
        if stdin_fd is not None and old_term is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_term)
        for _ in range(12):
            node.cmd.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.02)
        if auto_interval > 0.0:
            print(
                f"\n[capture] session total OK={node._capture_ok_count}",
                flush=True,
            )
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        STACK.cleanup()
        print("\n[ok] simple chassis teleop stopped")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=(
            "Simple P5 chassis keyboard: mode=1 + rearm + /cmd_vel_real_test "
            "(WASD tap-to-accumulate; no ultrasonic gate)"
        )
    )
    p.add_argument("--max-vx", type=float, default=0.20)
    p.add_argument("--max-wz", type=float, default=0.40)
    p.add_argument(
        "--vx-step",
        type=float,
        default=0.05,
        help="linear speed added per W/S tap (m/s)",
    )
    p.add_argument(
        "--wz-step",
        type=float,
        default=0.10,
        help="angular speed added per A/D tap (rad/s)",
    )
    p.add_argument(
        "--wait-mode-sec",
        type=float,
        default=25.0,
        help="timeout waiting MANUAL_MAPPING RUNNING",
    )
    p.add_argument(
        "--force-restart-driver",
        action="store_true",
        help="always start a new base_driver (do not reuse)",
    )
    p.add_argument(
        "--require-existing-driver",
        action="store_true",
        help="fail if /base_driver_node is not already running (menu 47)",
    )
    p.add_argument(
        "--auto-capture-interval-m",
        type=float,
        default=0.0,
        help="if >0, short-stop and call capture every N meters of /odom path",
    )
    p.add_argument(
        "--capture-service",
        default="/washbot/semantic/capture",
        help="std_srvs/Trigger service for auto-capture",
    )
    p.add_argument(
        "--capture-hold-dwell-sec",
        type=float,
        default=0.5,
        help="seconds to hold zero speed before calling capture",
    )
    p.add_argument(
        "--self-test",
        action="store_true",
        help="after ready, publish brief forward cmd and exit PASS/FAIL",
    )
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
