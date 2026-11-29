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

"""Protocol 5 straight-line odom test (same motion stack as mode 46).

Default: continuous drive to total_distance_m (no mid stop). Optional mid-stop
when stop_distance_m > 0. Publishes /cmd_vel_real_test with mode=1 + rearm.

Logs full diagnostics from ARMING:
  - straight_traj_diag.csv (10 Hz wide table)
  - straight_traj_velocity.csv (slim velocity columns)
  - straight_traj_events.csv (gate / class edges)
"""

from __future__ import annotations

import argparse
import atexit
import csv
import math
import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty
from collections import Counter
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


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

# BaseState.status_flags bits (washbot_msgs/BaseState.msg)
SF_BITS: Tuple[Tuple[str, int], ...] = (
    ("sf_motor_en", 1),
    ("sf_cmd_timeout", 2),
    ("sf_comm_hard_timeout", 4),
    ("sf_estop", 8),
    ("sf_us_limited", 16),
    ("sf_us_stop", 32),
    ("sf_us_fault", 64),
    ("sf_left_enc_fault", 128),
    ("sf_right_enc_fault", 256),
    ("sf_left_drv_fault", 512),
    ("sf_right_drv_fault", 1024),
    ("sf_overcurrent", 2048),
    ("sf_undervoltage", 4096),
    ("sf_overtemp", 8192),
    ("sf_crc_error", 16384),
    ("sf_frame_error", 32768),
    ("sf_odom_invalid", 65536),
    ("sf_brake", 131072),
    ("sf_lower_restarted", 262144),
    ("sf_cmd_rejected", 524288),
    ("sf_ctrl_overrun", 1048576),
    ("sf_us_stale", 2097152),
    ("sf_us_crosstalk", 4194304),
)

# BaseLinkState.motion_inhibit_reasons bits
INH_BITS: Tuple[Tuple[str, int], ...] = (
    ("inh_comm_not_ready", 1),
    ("inh_rearm", 2),
    ("inh_base_safety", 4),
    ("inh_us_danger", 8),
    ("inh_us_stale", 16),
    ("inh_us_fault", 32),
    ("inh_us_unavailable", 64),
    ("inh_mode_transition", 128),
    ("inh_imu_stale", 256),
    ("inh_imu_fault", 512),
    ("inh_imu_unavailable", 1024),
    ("inh_odom_unavailable", 2048),
)

DIAG_HEADER: List[str] = (
    [
        "t_s",
        "s_m",
        "traj_state",
        "pose_source",
        "gate_class",
        "cmd_vx",
        "odom_vx",
        "odom_wz",
        "wheel_vx",
        "wheel_wz",
        "vx_command",
        "vx_applied",
        "vx_actual",
        "wz_command",
        "wz_applied",
        "wz_actual",
        "left_vx",
        "right_vx",
        "left_ticks",
        "right_ticks",
        "cmd_age_ms",
        "battery_mv",
        "control_mode",
        "safety_state",
        "status_flags",
    ]
    + [name for name, _ in SF_BITS]
    + [
        "link_state",
        "transport_connected",
        "base_state_fresh",
        "us_state_fresh",
        "session_ready",
        "motion_allowed",
        "communication_ready",
        "motion_inhibited",
        "fresh_twist_required",
        "communication_rearm_required",
        "motion_inhibit_reasons",
    ]
    + [name for name, _ in INH_BITS]
    + [
        "odom_availability",
        "ultrasonic_availability",
        "imu_availability",
        "requested_control_mode",
        "observed_control_mode",
        "link_reason",
        "us0_mm",
        "us1_mm",
        "us2_mm",
        "us3_mm",
        "us_valid_mask",
        "us_warning_mask",
        "us_stop_mask",
        "us_hard_stop_mask",
        "us_fault_mask",
        "us_safety_state",
        "forward_limit_mm_s",
        "reverse_limit_mm_s",
        "rotation_limit_mrad_s",
        "sys_mode",
        "sys_task_state",
        "sys_fault_code",
        "age_base_ms",
        "age_link_ms",
        "age_us_ms",
        "age_sys_ms",
        "age_odom_ms",
        "age_wheel_ms",
    ]
)

EVENT_HEADER: List[str] = [
    "t_s",
    "event",
    "gate_class",
    "traj_state",
    "cmd_vx",
    "vx_applied",
    "vx_actual",
    "motion_allowed",
    "fresh_twist_required",
    "communication_rearm_required",
    "motion_inhibit_reasons",
    "safety_state",
    "status_flags",
    "link_state",
    "us_stop_mask",
    "us_fault_mask",
    "link_reason",
]

VELOCITY_HEADER: List[str] = [
    "t_s",
    "s_m",
    "cmd_vx",
    "odom_vx",
    "wheel_vx",
    "vx_actual",
    "vx_applied",
    "left_vx",
    "right_vx",
    "state",
]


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


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _bit(flags: int, mask: int) -> int:
    return 1 if (int(flags) & int(mask)) else 0


def _age_ms(recv_t: Optional[float], now: float) -> float:
    if recv_t is None:
        return float("nan")
    return max(0.0, (now - recv_t) * 1000.0)


def classify_gate(
    traj_state: str, cmd_vx: float, vx_applied: float, vx_actual: float
) -> str:
    if traj_state == "ARMING":
        return "arming"
    if traj_state in ("DONE", "ABORTED"):
        return "done"
    if abs(cmd_vx) < 0.02:
        return "cmd_idle"
    if abs(vx_applied) < 0.02:
        return "gate_zero"
    if abs(vx_actual) < 0.02:
        return "track_lag"
    return "ok"


def base_driver_node_present() -> bool:
    try:
        import rclpy
        from rclpy.node import Node

        rclpy.init(args=None)
        node = Node("washbot_probe_base_driver_traj")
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
    log_bd = open(log_path, "w", encoding="utf-8")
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


def read_key(timeout_sec: float = 0.0) -> Optional[str]:
    ready, _, _ = select.select([sys.stdin], [], [], timeout_sec)
    if not ready:
        return None
    return sys.stdin.read(1)


def _write_csv(path: Path, header: List[str], rows: List[Dict[str, Any]]) -> None:
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=header, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def run(args: argparse.Namespace) -> int:
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_msgs.msg import UInt8, UInt64
    from washbot_msgs.msg import (
        BaseLinkState,
        BaseState,
        SystemState,
        UltrasonicState,
    )

    atexit.register(STACK.cleanup)

    use_mid_stop = float(args.stop_distance_m) > 0.0
    if use_mid_stop and args.total_distance_m <= args.stop_distance_m:
        raise SystemExit(
            "require stop_distance_m < total_distance_m when mid-stop enabled "
            f"(got stop={args.stop_distance_m} total={args.total_distance_m})"
        )
    if args.total_distance_m <= 0.0:
        raise SystemExit(
            f"total_distance_m must be > 0 (got {args.total_distance_m})"
        )
    if args.cruise_vx <= 0.0 or args.cruise_vx > args.max_vx:
        raise SystemExit(
            f"cruise_vx must be in (0, max_vx]; got {args.cruise_vx}/{args.max_vx}"
        )

    log_dir = Path(os.environ.get("RUN_DIR", "/tmp"))
    log_dir.mkdir(parents=True, exist_ok=True)
    bd_log = log_dir / "simple_chassis_straight_traj_bd.log"
    diag_csv_path = log_dir / "straight_traj_diag.csv"
    velocity_csv_path = log_dir / "straight_traj_velocity.csv"
    events_csv_path = log_dir / "straight_traj_events.csv"

    reuse = not args.force_restart_driver
    if reuse and base_driver_node_present():
        print("[ok] reusing existing /base_driver_node")
    else:
        if reuse:
            print("[..] /base_driver_node not found; starting BD")
        else:
            print("[..] --force-restart-driver: starting BD")
        start_base_driver(args.max_vx, args.max_wz, bd_log)

    class StraightTrajNode(Node):
        def __init__(self) -> None:
            super().__init__("simple_chassis_straight_traj")
            self.link: Optional[BaseLinkState] = None
            self.base: Optional[BaseState] = None
            self.us: Optional[UltrasonicState] = None
            self.sys: Optional[SystemState] = None
            self.diag: Dict[str, str] = {}
            self.rearmed = False
            self.have_pose = False
            self.origin: Optional[Tuple[float, float]] = None
            self.heading: Optional[Tuple[float, float]] = None
            self.s_m = 0.0
            self.xy: Optional[Tuple[float, float]] = None
            self.cmd_vx = 0.0
            self.odom_vx = 0.0
            self.odom_wz = 0.0
            self.wheel_vx = 0.0
            self.wheel_wz = 0.0
            self.pose_source = ""
            self.state = "ARMING"
            self.log_enabled = False
            self.log_t0: Optional[float] = None
            self.recv_base: Optional[float] = None
            self.recv_link: Optional[float] = None
            self.recv_us: Optional[float] = None
            self.recv_sys: Optional[float] = None
            self.recv_odom: Optional[float] = None
            self.recv_wheel: Optional[float] = None
            self.diag_rows: List[Dict[str, Any]] = []
            self.event_rows: List[Dict[str, Any]] = []
            self._prev_edge: Optional[Dict[str, Any]] = None
            self._prev_gate_class: Optional[str] = None

            self.create_subscription(
                BaseLinkState, "/base/link_state", self.on_link, 10
            )
            self.create_subscription(BaseState, "/base/state", self.on_base_state, 30)
            self.create_subscription(
                UltrasonicState, "/base/ultrasonic_state", self.on_us, 30
            )
            self.create_subscription(
                SystemState, "/base/system_state", self.on_sys, 30
            )
            self.create_subscription(
                DiagnosticArray, "/diagnostics", self.on_diag, 10
            )
            self.create_subscription(Odometry, "/odom", self.on_odom, 30)
            self.create_subscription(
                Odometry, "/wheel/odom", self.on_wheel_odom, 30
            )
            self.cmd = self.create_publisher(Twist, "/cmd_vel_real_test", 10)
            self.rearm = self.create_publisher(
                UInt64, "/base/communication_rearm_ack", 10
            )
            self.mode = self.create_publisher(UInt8, "/base/mode_command", 10)
            self.create_timer(0.2, self.keep_mode)
            # 20 Hz: keep cmd alive vs base_driver cmd_timeout_ms=250
            self.create_timer(0.05, self._publish_cmd_timer)
            # 10 Hz diagnostics
            self.create_timer(0.1, self._log_diag_timer)

        def on_link(self, msg: BaseLinkState) -> None:
            self.link = msg
            self.recv_link = time.monotonic()

        def on_base_state(self, msg: BaseState) -> None:
            self.base = msg
            self.recv_base = time.monotonic()

        def on_us(self, msg: UltrasonicState) -> None:
            self.us = msg
            self.recv_us = time.monotonic()

        def on_sys(self, msg: SystemState) -> None:
            self.sys = msg
            self.recv_sys = time.monotonic()

        def on_diag(self, msg: DiagnosticArray) -> None:
            for status in msg.status:
                if (
                    "mode_camera_echo" not in status.name
                    and "protocol5/communication" not in status.name
                ):
                    continue
                for kv in status.values:
                    self.diag[kv.key] = kv.value

        def mode_echo_ok(self) -> bool:
            echo = str(self.diag.get("mode_echo_matches", "")).lower()
            has_req = str(self.diag.get("mode_has_request", "")).lower()
            return echo in ("true", "1") and has_req in ("true", "1", "")

        def system_mode_ok(self) -> bool:
            if self.sys is None:
                return False
            # mode 1 = MANUAL_MAPPING; task 2=Running, 3=Paused (MCU may stay
            # Paused until first accepted velocity, same as teleop).
            return int(self.sys.mode) == 1 and int(self.sys.state) in (2, 3)

        def _update_pose_from_odom(self, msg: Odometry, source: str) -> None:
            x = float(msg.pose.pose.position.x)
            y = float(msg.pose.pose.position.y)
            if self.origin is None:
                q = msg.pose.pose.orientation
                yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
                self.origin = (x, y)
                self.heading = (math.cos(yaw), math.sin(yaw))
                self.have_pose = True
                self.pose_source = source
                self.s_m = 0.0
                self.xy = (x, y)
                return
            if source != self.pose_source:
                return
            assert self.heading is not None and self.origin is not None
            self.xy = (x, y)
            dx = x - self.origin[0]
            dy = y - self.origin[1]
            self.s_m = dx * self.heading[0] + dy * self.heading[1]

        def on_odom(self, msg: Odometry) -> None:
            self.odom_vx = float(msg.twist.twist.linear.x)
            self.odom_wz = float(msg.twist.twist.angular.z)
            self.recv_odom = time.monotonic()
            self._update_pose_from_odom(msg, "odom")

        def on_wheel_odom(self, msg: Odometry) -> None:
            self.wheel_vx = float(msg.twist.twist.linear.x)
            self.wheel_wz = float(msg.twist.twist.angular.z)
            self.recv_wheel = time.monotonic()
            self._update_pose_from_odom(msg, "wheel")

        def keep_mode(self) -> None:
            if self.link is None:
                return
            if self.link.communication_rearm_required:
                ack = UInt64()
                ack.data = int(self.link.command_generation)
                self.rearm.publish(ack)
                if not self.rearmed:
                    self.rearmed = True
                    self.get_logger().info(f"rearm gen={ack.data}")
            mode = UInt8()
            mode.data = 1
            self.mode.publish(mode)

        def set_cmd_vx(self, vx: float) -> None:
            self.cmd_vx = float(vx)

        def _publish_cmd_timer(self) -> None:
            twist = Twist()
            twist.linear.x = float(self.cmd_vx)
            twist.angular.z = 0.0
            self.cmd.publish(twist)

        def begin_logging(self) -> None:
            self.log_t0 = time.monotonic()
            self.log_enabled = True
            self.diag_rows.clear()
            self.event_rows.clear()
            self._prev_edge = None
            self._prev_gate_class = None

        def _snapshot(self, now: float) -> Dict[str, Any]:
            base = self.base
            link = self.link
            us = self.us
            sys_msg = self.sys

            vx_command = float(base.vx_command_mm_s) / 1000.0 if base else 0.0
            vx_applied = float(base.vx_applied_mm_s) / 1000.0 if base else 0.0
            vx_actual = float(base.vx_actual_mm_s) / 1000.0 if base else 0.0
            wz_command = float(base.wz_command_mrad_s) / 1000.0 if base else 0.0
            wz_applied = float(base.wz_applied_mrad_s) / 1000.0 if base else 0.0
            wz_actual = float(base.wz_actual_mrad_s) / 1000.0 if base else 0.0
            left_vx = float(base.left_velocity_mm_s) / 1000.0 if base else 0.0
            right_vx = float(base.right_velocity_mm_s) / 1000.0 if base else 0.0
            status_flags = int(base.status_flags) if base else 0
            safety_state = int(base.safety_state) if base else -1
            inhibit = int(link.motion_inhibit_reasons) if link else 0
            us_stop = int(us.stop_mask) if us else 0
            us_fault = int(us.fault_mask) if us else 0
            dists = list(us.distance_mm) if us else [65535, 65535, 65535, 65535]
            while len(dists) < 4:
                dists.append(65535)

            gate_class = classify_gate(
                self.state, float(self.cmd_vx), vx_applied, vx_actual
            )
            t_s = (
                (now - self.log_t0) if self.log_t0 is not None else float("nan")
            )

            row: Dict[str, Any] = {
                "t_s": t_s,
                "s_m": float(self.s_m),
                "traj_state": str(self.state),
                "pose_source": self.pose_source or "",
                "gate_class": gate_class,
                "cmd_vx": float(self.cmd_vx),
                "odom_vx": float(self.odom_vx),
                "odom_wz": float(self.odom_wz),
                "wheel_vx": float(self.wheel_vx),
                "wheel_wz": float(self.wheel_wz),
                "vx_command": vx_command,
                "vx_applied": vx_applied,
                "vx_actual": vx_actual,
                "wz_command": wz_command,
                "wz_applied": wz_applied,
                "wz_actual": wz_actual,
                "left_vx": left_vx,
                "right_vx": right_vx,
                "left_ticks": int(base.left_ticks) if base else 0,
                "right_ticks": int(base.right_ticks) if base else 0,
                "cmd_age_ms": int(base.cmd_age_ms) if base else -1,
                "battery_mv": int(base.battery_mv) if base else -1,
                "control_mode": int(base.control_mode) if base else -1,
                "safety_state": safety_state,
                "status_flags": status_flags,
                "link_state": int(link.state) if link else -1,
                "transport_connected": int(bool(link.transport_connected))
                if link
                else 0,
                "base_state_fresh": int(bool(link.base_state_fresh)) if link else 0,
                "us_state_fresh": int(bool(link.ultrasonic_state_fresh))
                if link
                else 0,
                "session_ready": int(bool(link.session_ready)) if link else 0,
                "motion_allowed": int(bool(link.motion_allowed)) if link else 0,
                "communication_ready": int(bool(link.communication_ready))
                if link
                else 0,
                "motion_inhibited": int(bool(link.motion_inhibited)) if link else 0,
                "fresh_twist_required": int(bool(link.fresh_twist_required))
                if link
                else 0,
                "communication_rearm_required": int(
                    bool(link.communication_rearm_required)
                )
                if link
                else 0,
                "motion_inhibit_reasons": inhibit,
                "odom_availability": int(link.odom_availability) if link else -1,
                "ultrasonic_availability": int(link.ultrasonic_availability)
                if link
                else -1,
                "imu_availability": int(link.imu_availability) if link else -1,
                "requested_control_mode": int(link.requested_control_mode)
                if link
                else -1,
                "observed_control_mode": int(link.observed_control_mode)
                if link
                else -1,
                "link_reason": str(link.reason) if link else "",
                "us0_mm": int(dists[0]),
                "us1_mm": int(dists[1]),
                "us2_mm": int(dists[2]),
                "us3_mm": int(dists[3]),
                "us_valid_mask": int(us.valid_mask) if us else 0,
                "us_warning_mask": int(us.warning_mask) if us else 0,
                "us_stop_mask": us_stop,
                "us_hard_stop_mask": int(us.hard_stop_mask) if us else 0,
                "us_fault_mask": us_fault,
                "us_safety_state": int(us.safety_state) if us else -1,
                "forward_limit_mm_s": int(us.forward_limit_mm_s) if us else -1,
                "reverse_limit_mm_s": int(us.reverse_limit_mm_s) if us else -1,
                "rotation_limit_mrad_s": int(us.rotation_limit_mrad_s) if us else -1,
                "sys_mode": int(sys_msg.mode) if sys_msg else -1,
                "sys_task_state": int(sys_msg.state) if sys_msg else -1,
                "sys_fault_code": int(sys_msg.fault_code) if sys_msg else -1,
                "age_base_ms": _age_ms(self.recv_base, now),
                "age_link_ms": _age_ms(self.recv_link, now),
                "age_us_ms": _age_ms(self.recv_us, now),
                "age_sys_ms": _age_ms(self.recv_sys, now),
                "age_odom_ms": _age_ms(self.recv_odom, now),
                "age_wheel_ms": _age_ms(self.recv_wheel, now),
            }
            for name, mask in SF_BITS:
                row[name] = _bit(status_flags, mask)
            for name, mask in INH_BITS:
                row[name] = _bit(inhibit, mask)
            return row

        def _emit_event(self, event: str, row: Dict[str, Any]) -> None:
            self.event_rows.append(
                {
                    "t_s": row["t_s"],
                    "event": event,
                    "gate_class": row["gate_class"],
                    "traj_state": row["traj_state"],
                    "cmd_vx": row["cmd_vx"],
                    "vx_applied": row["vx_applied"],
                    "vx_actual": row["vx_actual"],
                    "motion_allowed": row["motion_allowed"],
                    "fresh_twist_required": row["fresh_twist_required"],
                    "communication_rearm_required": row[
                        "communication_rearm_required"
                    ],
                    "motion_inhibit_reasons": row["motion_inhibit_reasons"],
                    "safety_state": row["safety_state"],
                    "status_flags": row["status_flags"],
                    "link_state": row["link_state"],
                    "us_stop_mask": row["us_stop_mask"],
                    "us_fault_mask": row["us_fault_mask"],
                    "link_reason": row["link_reason"],
                }
            )

        def _check_edges(self, row: Dict[str, Any]) -> None:
            keys = (
                "motion_allowed",
                "fresh_twist_required",
                "communication_rearm_required",
                "motion_inhibit_reasons",
                "link_state",
                "safety_state",
                "status_flags",
                "us_stop_mask",
                "us_fault_mask",
            )
            prev = self._prev_edge
            if prev is None:
                self._emit_event("start", row)
            else:
                changed = [k for k in keys if prev.get(k) != row.get(k)]
                if changed:
                    self._emit_event("edge:" + ",".join(changed), row)
            if self._prev_gate_class is None:
                self._prev_gate_class = row["gate_class"]
            elif row["gate_class"] != self._prev_gate_class:
                self._emit_event(
                    f"gate_class:{self._prev_gate_class}->{row['gate_class']}",
                    row,
                )
                self._prev_gate_class = row["gate_class"]
            self._prev_edge = {k: row[k] for k in keys}

        def _log_diag_timer(self) -> None:
            if not self.log_enabled or self.log_t0 is None:
                return
            now = time.monotonic()
            row = self._snapshot(now)
            self.diag_rows.append(row)
            self._check_edges(row)

        def armed(self) -> bool:
            """Ready to drive: link + MANUAL_MAPPING + mode echo (same as 46)."""
            if self.link is None:
                return False
            link_ok = (
                not bool(self.link.communication_rearm_required)
                and bool(self.link.communication_ready)
                and bool(self.link.motion_allowed)
                and not bool(self.link.fresh_twist_required)
            )
            return link_ok and self.system_mode_ok() and self.mode_echo_ok()

        def arming_detail(self) -> str:
            link = self.link
            echo = self.diag.get("mode_echo_matches", "?")
            diag_allowed = self.diag.get("motion_allowed", "?")
            sys_mode = getattr(self.sys, "mode", None)
            sys_state = getattr(self.sys, "state", None)
            if link is None:
                return (
                    "link=NONE pose=%s sys=%s/%s mode_echo=%s"
                    % (self.have_pose, sys_mode, sys_state, echo)
                )
            return (
                "link=OK rearm_req=%s ready=%s motion_allowed=%s "
                "fresh_twist=%s pose=%s(%s) sys=%s/%s mode_echo=%s "
                "diag_motion_allowed=%s"
                % (
                    bool(link.communication_rearm_required),
                    bool(link.communication_ready),
                    bool(link.motion_allowed),
                    bool(link.fresh_twist_required),
                    self.have_pose,
                    self.pose_source or "none",
                    sys_mode,
                    sys_state,
                    echo,
                    diag_allowed,
                )
            )

    rclpy.init(args=None)
    node = StraightTrajNode()

    stdin_fd = None
    old_term = None
    if sys.stdin.isatty():
        stdin_fd = sys.stdin.fileno()
        old_term = termios.tcgetattr(stdin_fd)
        tty.setcbreak(stdin_fd)

    state = "ARMING"
    node.state = state
    hold_until = 0.0
    arm_t0 = time.monotonic()
    drive_t0: Optional[float] = None
    t_mid = None
    t_end = None
    s_at_mid = None
    s_at_end = None
    aborted = False
    tolerance = float(args.tolerance_m)

    if use_mid_stop:
        print(
            f"[traj] total={args.total_distance_m:.2f}m "
            f"stop_at={args.stop_distance_m:.2f}m "
            f"dwell={args.stop_dwell_sec:.1f}s "
            f"cruise_vx={args.cruise_vx:.2f} "
            f"tol={tolerance:.2f}m"
        )
    else:
        print(
            f"[traj] continuous total={args.total_distance_m:.2f}m "
            f"(no mid-stop) cruise_vx={args.cruise_vx:.2f} "
            f"tol={tolerance:.2f}m"
        )
    print(f"[traj] diag CSV → {diag_csv_path}")
    print(f"[traj] velocity CSV → {velocity_csv_path}")
    print(f"[traj] events CSV → {events_csv_path}")
    print(
        "[traj] Space/q abort; waiting ARMING "
        "(mode=1 + mode_echo + link ready + /odom|/wheel/odom)..."
    )

    node.begin_logging()
    last_arm_print = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            key = read_key(0.0) if stdin_fd is not None else None
            if key in ("q", "Q", " ", "\r", "\n"):
                aborted = True
                node.set_cmd_vx(0.0)
                node.state = state
                print(f"\n[abort] key={repr(key)} s={node.s_m:.3f}m state={state}")
                break

            if state == "ARMING":
                node.set_cmd_vx(0.0)
                node.state = state
                now = time.monotonic()
                if now - last_arm_print >= 1.0:
                    last_arm_print = now
                    print(f"  .. ARMING {node.arming_detail()}", flush=True)
                if node.armed() and node.have_pose:
                    drive_t0 = time.monotonic()
                    if use_mid_stop:
                        state = "DRIVE_TO_MID"
                        print(
                            f"[traj] DRIVE_TO_MID from "
                            f"({node.origin[0]:.3f},{node.origin[1]:.3f}) "
                            f"heading=({node.heading[0]:.3f},{node.heading[1]:.3f}) "
                            f"pose_source={node.pose_source}"
                        )
                    else:
                        state = "DRIVE"
                        print(
                            f"[traj] DRIVE from "
                            f"({node.origin[0]:.3f},{node.origin[1]:.3f}) "
                            f"heading=({node.heading[0]:.3f},{node.heading[1]:.3f}) "
                            f"pose_source={node.pose_source}"
                        )
                    node.state = state
                elif time.monotonic() - arm_t0 > 20.0:
                    raise SystemExit(
                        "timeout waiting for rearm + odom (%s)"
                        % node.arming_detail()
                    )
                continue

            if state == "DRIVE":
                node.state = state
                if node.s_m >= args.total_distance_m - tolerance:
                    node.set_cmd_vx(0.0)
                    s_at_end = node.s_m
                    t_end = time.monotonic()
                    state = "DONE"
                    node.state = state
                    print(f"[traj] DONE s={node.s_m:.3f}m")
                    break
                node.set_cmd_vx(args.cruise_vx)
                continue

            if state == "DRIVE_TO_MID":
                node.state = state
                if node.s_m >= args.stop_distance_m - tolerance:
                    node.set_cmd_vx(0.0)
                    s_at_mid = node.s_m
                    t_mid = time.monotonic()
                    hold_until = t_mid + float(args.stop_dwell_sec)
                    state = "HOLD"
                    node.state = state
                    print(
                        f"[traj] HOLD at s={node.s_m:.3f}m "
                        f"(target {args.stop_distance_m:.2f}) "
                        f"for {args.stop_dwell_sec:.1f}s"
                    )
                else:
                    node.set_cmd_vx(args.cruise_vx)
                continue

            if state == "HOLD":
                node.set_cmd_vx(0.0)
                node.state = state
                if time.monotonic() >= hold_until:
                    state = "DRIVE_TO_END"
                    node.state = state
                    print(
                        f"[traj] DRIVE_TO_END toward {args.total_distance_m:.2f}m "
                        f"(s={node.s_m:.3f})"
                    )
                continue

            if state == "DRIVE_TO_END":
                node.state = state
                if node.s_m >= args.total_distance_m - tolerance:
                    node.set_cmd_vx(0.0)
                    s_at_end = node.s_m
                    t_end = time.monotonic()
                    state = "DONE"
                    node.state = state
                    print(f"[traj] DONE s={node.s_m:.3f}m")
                    break
                node.set_cmd_vx(args.cruise_vx)
                continue
    finally:
        node.set_cmd_vx(0.0)
        node.state = "DONE" if not aborted else "ABORTED"
        for _ in range(12):
            rclpy.spin_once(node, timeout_sec=0.02)
        if stdin_fd is not None and old_term is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_term)

        # One final sample with DONE/ABORTED state.
        if node.log_enabled:
            final_row = node._snapshot(time.monotonic())
            node.diag_rows.append(final_row)
            node._check_edges(final_row)

        drive_rows = [
            r
            for r in node.diag_rows
            if r.get("traj_state")
            in ("DRIVE", "DRIVE_TO_MID", "DRIVE_TO_END", "HOLD")
        ]
        odom_samples = [float(r["odom_vx"]) for r in drive_rows]
        actual_samples = [float(r["vx_actual"]) for r in drive_rows]
        class_counts = Counter(str(r["gate_class"]) for r in node.diag_rows)

        def _minmax_mean(vals: List[float]) -> Tuple[float, float, float]:
            if not vals:
                return float("nan"), float("nan"), float("nan")
            return min(vals), max(vals), sum(vals) / len(vals)

        odom_min, odom_max, odom_mean = _minmax_mean(odom_samples)
        actual_min, actual_max, actual_mean = _minmax_mean(actual_samples)

        # Longest contiguous gate_zero while commanding motion.
        longest_gate_zero_s = 0.0
        run_start: Optional[float] = None
        for row in node.diag_rows:
            if row.get("gate_class") == "gate_zero":
                if run_start is None:
                    run_start = float(row["t_s"])
                longest_gate_zero_s = max(
                    longest_gate_zero_s, float(row["t_s"]) - run_start
                )
            else:
                run_start = None

        safety_counts = Counter(
            int(r["safety_state"])
            for r in drive_rows
            if int(r.get("safety_state", -1)) >= 0
        )
        inhibit_counts = Counter(
            int(r["motion_inhibit_reasons"])
            for r in drive_rows
            if int(r.get("motion_inhibit_reasons", 0)) != 0
        )
        age_keys = (
            "age_base_ms",
            "age_link_ms",
            "age_us_ms",
            "age_sys_ms",
            "age_odom_ms",
            "age_wheel_ms",
        )
        max_ages = {}
        for key in age_keys:
            vals = [
                float(r[key])
                for r in node.diag_rows
                if r.get(key) is not None and not math.isnan(float(r[key]))
            ]
            max_ages[key] = max(vals) if vals else float("nan")

        t_ref = drive_t0 if drive_t0 is not None else arm_t0

        try:
            _write_csv(diag_csv_path, DIAG_HEADER, node.diag_rows)
            print(
                f"[diag] wrote {diag_csv_path} ({len(node.diag_rows)} rows)"
            )
        except OSError as error:
            print(f"[diag] write failed: {error}")

        try:
            vel_rows = [
                {
                    "t_s": r["t_s"],
                    "s_m": r["s_m"],
                    "cmd_vx": r["cmd_vx"],
                    "odom_vx": r["odom_vx"],
                    "wheel_vx": r["wheel_vx"],
                    "vx_actual": r["vx_actual"],
                    "vx_applied": r["vx_applied"],
                    "left_vx": r["left_vx"],
                    "right_vx": r["right_vx"],
                    "state": r["traj_state"],
                }
                for r in node.diag_rows
            ]
            _write_csv(velocity_csv_path, VELOCITY_HEADER, vel_rows)
            print(
                f"[velocity] wrote {velocity_csv_path} ({len(vel_rows)} rows)"
            )
        except OSError as error:
            print(f"[velocity] write failed: {error}")

        try:
            _write_csv(events_csv_path, EVENT_HEADER, node.event_rows)
            print(
                f"[events] wrote {events_csv_path} ({len(node.event_rows)} rows)"
            )
        except OSError as error:
            print(f"[events] write failed: {error}")

        class_summary = ",".join(
            f"{name}:{count}" for name, count in sorted(class_counts.items())
        )
        safety_summary = ",".join(
            f"{code}:{count}" for code, count in safety_counts.most_common(5)
        )
        inhibit_summary = ",".join(
            f"0x{code:x}:{count}" for code, count in inhibit_counts.most_common(5)
        )

        summary_lines = [
            f"aborted={aborted}",
            f"final_state={state}",
            f"s_final_m={node.s_m:.4f}",
            f"s_at_mid_m={s_at_mid if s_at_mid is not None else 'na'}",
            f"s_at_end_m={s_at_end if s_at_end is not None else 'na'}",
            f"t_mid_s={(t_mid - t_ref) if t_mid is not None else 'na'}",
            f"t_end_s={(t_end - t_ref) if t_end is not None else 'na'}",
            f"stop_distance_m={args.stop_distance_m}",
            f"total_distance_m={args.total_distance_m}",
            f"cruise_vx={args.cruise_vx}",
            f"diag_csv={diag_csv_path}",
            f"velocity_csv={velocity_csv_path}",
            f"events_csv={events_csv_path}",
            f"odom_vx_min={odom_min:.4f}" if odom_samples else "odom_vx_min=na",
            f"odom_vx_max={odom_max:.4f}" if odom_samples else "odom_vx_max=na",
            f"odom_vx_mean={odom_mean:.4f}" if odom_samples else "odom_vx_mean=na",
            (
                f"vx_actual_min={actual_min:.4f}"
                if actual_samples
                else "vx_actual_min=na"
            ),
            (
                f"vx_actual_max={actual_max:.4f}"
                if actual_samples
                else "vx_actual_max=na"
            ),
            (
                f"vx_actual_mean={actual_mean:.4f}"
                if actual_samples
                else "vx_actual_mean=na"
            ),
            f"gate_class_counts={class_summary or 'na'}",
            f"longest_gate_zero_s={longest_gate_zero_s:.3f}",
            f"safety_state_top={safety_summary or 'na'}",
            f"inhibit_reasons_top={inhibit_summary or 'na'}",
            f"events={len(node.event_rows)}",
            f"diag_samples={len(node.diag_rows)}",
        ]
        for key, value in max_ages.items():
            if math.isnan(value):
                summary_lines.append(f"max_{key}=na")
            else:
                summary_lines.append(f"max_{key}={value:.1f}")

        print("[summary] " + " ".join(summary_lines))
        summary_path = log_dir / "straight_traj_summary.txt"
        try:
            summary_path.write_text("\n".join(summary_lines) + "\n", encoding="utf-8")
            print(f"[summary] wrote {summary_path}")
        except OSError as error:
            print(f"[summary] write failed: {error}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        STACK.cleanup()
        print("[ok] simple chassis straight traj stopped")
    return 1 if aborted else 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "P5 straight traj: mode=1 + rearm + /cmd_vel_real_test + /odom "
            "projection; full gate/US/system diagnostics CSV; "
            "default continuous (stop_distance_m=0); optional mid-stop"
        )
    )
    parser.add_argument("--max-vx", type=float, default=0.20)
    parser.add_argument("--max-wz", type=float, default=0.40)
    parser.add_argument("--cruise-vx", type=float, default=0.10)
    parser.add_argument("--total-distance-m", type=float, default=1.6)
    parser.add_argument(
        "--stop-distance-m",
        type=float,
        default=0.0,
        help="mid-stop distance; <=0 means continuous drive (default)",
    )
    parser.add_argument("--stop-dwell-sec", type=float, default=2.0)
    parser.add_argument("--tolerance-m", type=float, default=0.05)
    parser.add_argument(
        "--force-restart-driver",
        action="store_true",
        help="always start a new base_driver instead of reusing",
    )
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return run(args)
    except KeyboardInterrupt:
        STACK.cleanup()
        print("\n[ok] interrupted")
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
