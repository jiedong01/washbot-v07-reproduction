#!/usr/bin/env python3
"""Safety-gated SSH-terminal keyboard control for Protocol 4 chassis topics."""

from __future__ import annotations

import argparse
import dataclasses
import os
import select
import signal
import sys
import termios
import time
import tty
from collections import deque
from typing import Deque, Dict, Iterable, List, Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import UInt64
from washbot_msgs.msg import BaseLinkState, BaseState, UltrasonicState


DEFAULT_TOPIC = "/cmd_vel_protocol41_bench"
PUBLISH_RATE_HZ = 20.0
DISPLAY_RATE_HZ = 2.0
DEFAULT_LINEAR_SPEED = 0.05
DEFAULT_ANGULAR_SPEED = 0.10
MIN_LINEAR_SPEED = 0.02
MAX_LINEAR_SPEED = 0.20
MIN_ANGULAR_SPEED = 0.05
MAX_ANGULAR_SPEED = 0.40
LINEAR_STEP = 0.01
ANGULAR_STEP = 0.05
ZERO_BURST_FRAMES = 12

MODE_STOP = 0
MODE_VELOCITY = 1

SAFETY_NAMES = {
    0: "NORMAL",
    1: "SPEED_LIMITED",
    2: "OBSTACLE_STOP",
    3: "CMD_TIMEOUT_STOP",
    4: "FAULT_STOP",
    5: "ESTOP",
    6: "DISABLED",
}

STATUS_MOTOR_ENABLED = 1 << 0
STATUS_CMD_TIMEOUT = 1 << 1
STATUS_COMM_HARD_TIMEOUT = 1 << 2
STATUS_ESTOP_ACTIVE = 1 << 3
STATUS_LEFT_DRIVER_FAULT = 1 << 9
STATUS_RIGHT_DRIVER_FAULT = 1 << 10
STATUS_OVERCURRENT = 1 << 11
STATUS_UNDERVOLTAGE = 1 << 12
STATUS_OVERTEMP = 1 << 13
STATUS_CRC_ERROR_RECENT = 1 << 14
STATUS_FRAME_ERROR_RECENT = 1 << 15
STATUS_ODOM_INVALID = 1 << 16
STATUS_COMMAND_REJECTED = 1 << 19
STATUS_CONTROL_LOOP_OVERRUN = 1 << 20
STATUS_ULTRASONIC_STOP = 1 << 5
STATUS_ULTRASONIC_FAULT = 1 << 6
STATUS_ULTRASONIC_STALE = 1 << 21

ULTRASONIC_ALL_MASK = 0x0F
ULTRASONIC_FORWARD_MASK = 0x03
ULTRASONIC_REVERSE_MASK = 0x0C
PROTOCOL5_ULTRASONIC_FORWARD_MASK = 0x06
ULTRASONIC_TIMEOUT_SECONDS = 0.5

BLOCKING_STATUS_BITS = {
    STATUS_CMD_TIMEOUT: "CMD_TIMEOUT",
    STATUS_COMM_HARD_TIMEOUT: "COMM_HARD_TIMEOUT",
    STATUS_ESTOP_ACTIVE: "ESTOP_ACTIVE",
    STATUS_LEFT_DRIVER_FAULT: "LEFT_DRIVER_FAULT",
    STATUS_RIGHT_DRIVER_FAULT: "RIGHT_DRIVER_FAULT",
    STATUS_OVERCURRENT: "OVERCURRENT",
    STATUS_UNDERVOLTAGE: "UNDERVOLTAGE",
    STATUS_OVERTEMP: "OVERTEMP",
    STATUS_CONTROL_LOOP_OVERRUN: "CONTROL_LOOP_OVERRUN",
}


@dataclasses.dataclass(frozen=True)
class ControlState:
    linear_speed: float = DEFAULT_LINEAR_SPEED
    angular_speed: float = DEFAULT_ANGULAR_SPEED
    motion: str = "stop"
    quit_requested: bool = False

    def command(self) -> Tuple[float, float]:
        if self.motion == "forward":
            return self.linear_speed, 0.0
        if self.motion == "reverse":
            return -self.linear_speed, 0.0
        if self.motion == "left":
            return 0.0, self.angular_speed
        if self.motion == "right":
            return 0.0, -self.angular_speed
        if self.motion == "mixed_forward_right":
            return self.linear_speed, -self.angular_speed
        return 0.0, 0.0


@dataclasses.dataclass(frozen=True)
class StateSnapshot:
    stamp_monotonic: float
    frame_seq: int
    session_id_echo: int
    cmd_seq_echo: int
    cmd_age_ms: int
    vx_command_mm_s: int
    wz_command_mrad_s: int
    vx_applied_mm_s: int
    wz_applied_mrad_s: int
    vx_actual_mm_s: int
    wz_actual_mrad_s: int
    left_velocity_mm_s: int
    right_velocity_mm_s: int
    control_mode: int
    safety_state: int
    status_flags: int


@dataclasses.dataclass(frozen=True)
class UltrasonicSnapshot:
    stamp_monotonic: float
    frame_seq: int
    distance_mm: Tuple[int, int, int, int]
    valid_mask: int
    active_mask: int
    stop_mask: int
    hard_stop_mask: int
    fault_mask: int
    safety_state: int


def ultrasonic_motion_mask(motion: str) -> int:
    """Return the formal Protocol 4.3 sensor mask for one motion."""
    if motion == "forward":
        return ULTRASONIC_FORWARD_MASK
    if motion == "reverse":
        return ULTRASONIC_REVERSE_MASK
    if motion in ("left", "right", "mixed_forward_right"):
        return ULTRASONIC_ALL_MASK
    return 0


def protocol43_direction_reasons(
    snapshot: UltrasonicSnapshot, motion: str
) -> List[str]:
    """Return direction-specific 4.3 stop/fault reasons.

    A front stop therefore still permits a new reverse command, and a rear
    stop permits a new forward command. Rotation always depends on all four
    channels. The STM32 remains authoritative for the final decision.
    """
    mask = ultrasonic_motion_mask(motion)
    reasons: List[str] = []
    if mask == 0:
        return reasons
    blocked_stop = snapshot.stop_mask & mask
    blocked_fault = snapshot.fault_mask & mask
    if blocked_stop:
        reasons.append(f"ULTRASONIC_STOP(mask=0x{blocked_stop:02X})")
    if blocked_fault:
        reasons.append(f"ULTRASONIC_FAULT(mask=0x{blocked_fault:02X})")
    return reasons


def protocol5_ultrasonic_motion_mask(motion: str) -> int:
    if motion == "forward":
        return PROTOCOL5_ULTRASONIC_FORWARD_MASK
    if motion in ("left", "right", "mixed_forward_right"):
        return ULTRASONIC_ALL_MASK
    return 0


def protocol5_direction_reasons(
    snapshot: UltrasonicSnapshot, motion: str
) -> List[str]:
    if motion == "reverse":
        return ["Protocol 5当前无已验证后向安全源，禁止反向"]
    reasons: List[str] = []
    if snapshot.hard_stop_mask:
        reasons.append(
            f"ULTRASONIC_HARD_STOP(mask=0x{snapshot.hard_stop_mask:02X})"
        )
    if snapshot.fault_mask:
        reasons.append(f"ULTRASONIC_FAULT(mask=0x{snapshot.fault_mask:02X})")
    mask = protocol5_ultrasonic_motion_mask(motion)
    blocked_stop = snapshot.stop_mask & mask
    if blocked_stop:
        reasons.append(f"ULTRASONIC_STOP(mask=0x{blocked_stop:02X})")
    return reasons


def _stepped(value: float, delta: float, minimum: float, maximum: float) -> float:
    return round(min(maximum, max(minimum, value + delta)) + 1.0e-9, 2)


def interpret_key(
    key: str,
    state: ControlState,
    allow_protocol43_mixed: bool = False,
) -> ControlState:
    """Return the held command state after one keyboard event."""
    key = key.lower()
    if key == "w":
        return dataclasses.replace(state, motion="forward")
    if key == "s":
        return dataclasses.replace(state, motion="reverse")
    if key == "a":
        return dataclasses.replace(state, motion="left")
    if key == "d":
        return dataclasses.replace(state, motion="right")
    if key == "e" and allow_protocol43_mixed:
        return dataclasses.replace(state, motion="mixed_forward_right")
    if key in (" ", "x"):
        return dataclasses.replace(state, motion="stop")
    if key == "r":
        return dataclasses.replace(
            state,
            linear_speed=_stepped(
                state.linear_speed, LINEAR_STEP, MIN_LINEAR_SPEED, MAX_LINEAR_SPEED
            ),
        )
    if key == "f":
        return dataclasses.replace(
            state,
            linear_speed=_stepped(
                state.linear_speed, -LINEAR_STEP, MIN_LINEAR_SPEED, MAX_LINEAR_SPEED
            ),
        )
    if key == "t":
        return dataclasses.replace(
            state,
            angular_speed=_stepped(
                state.angular_speed,
                ANGULAR_STEP,
                MIN_ANGULAR_SPEED,
                MAX_ANGULAR_SPEED,
            ),
        )
    if key == "g":
        return dataclasses.replace(
            state,
            angular_speed=_stepped(
                state.angular_speed,
                -ANGULAR_STEP,
                MIN_ANGULAR_SPEED,
                MAX_ANGULAR_SPEED,
            ),
        )
    if key == "q":
        return dataclasses.replace(state, motion="stop", quit_requested=True)
    return state


def blocking_state_reasons(
    snapshot: StateSnapshot, require_valid_odom: bool = False
) -> List[str]:
    """Return motion faults, optionally treating invalid odometry as blocking."""
    reasons: List[str] = []
    if snapshot.safety_state in (3, 4, 5):
        reasons.append(SAFETY_NAMES[snapshot.safety_state])
    for bit, name in BLOCKING_STATUS_BITS.items():
        if snapshot.status_flags & bit:
            reasons.append(name)
    if require_valid_odom and snapshot.status_flags & STATUS_ODOM_INVALID:
        reasons.append("ODOM_INVALID")
    return reasons


def lower_controller_rejected(snapshot: StateSnapshot) -> bool:
    command_nonzero = (
        snapshot.vx_command_mm_s != 0 or snapshot.wz_command_mrad_s != 0
    )
    applied_zero = (
        snapshot.vx_applied_mm_s == 0 and snapshot.wz_applied_mrad_s == 0
    )
    return command_nonzero and applied_zero and snapshot.control_mode != MODE_VELOCITY


def snapshot_from_message(message: BaseState, now: float) -> StateSnapshot:
    return StateSnapshot(
        stamp_monotonic=now,
        frame_seq=int(message.frame_seq),
        session_id_echo=int(message.session_id_echo),
        cmd_seq_echo=int(message.cmd_seq_echo),
        cmd_age_ms=int(message.cmd_age_ms),
        vx_command_mm_s=int(message.vx_command_mm_s),
        wz_command_mrad_s=int(message.wz_command_mrad_s),
        vx_applied_mm_s=int(message.vx_applied_mm_s),
        wz_applied_mrad_s=int(message.wz_applied_mrad_s),
        vx_actual_mm_s=int(message.vx_actual_mm_s),
        wz_actual_mrad_s=int(message.wz_actual_mrad_s),
        left_velocity_mm_s=int(message.left_velocity_mm_s),
        right_velocity_mm_s=int(message.right_velocity_mm_s),
        control_mode=int(message.control_mode),
        safety_state=int(message.safety_state),
        status_flags=int(message.status_flags),
    )


def _diagnostic_level(value: object) -> int:
    if isinstance(value, (bytes, bytearray)):
        if len(value) != 1:
            raise ValueError("diagnostic level byte field must contain exactly one byte")
        return value[0]
    return int(value)


def _diagnostic_values(values: Iterable[object]) -> Dict[str, str]:
    return {str(item.key): str(item.value) for item in values}


def is_required_protocol_diagnostic(name: str, protocol_version: str) -> bool:
    if protocol_version == "5.0":
        return name == "washbot_base_driver/protocol5/communication"
    return name.startswith("washbot_base_driver/protocol4")


class Protocol41KeyboardTeleop(Node):
    def __init__(
        self,
        topic: str,
        linear_speed: float,
        angular_speed: float,
        require_valid_odom: bool = False,
        fixed_speed: bool = False,
        require_protocol43: bool = False,
        require_protocol5: bool = False,
    ) -> None:
        super().__init__("protocol41_keyboard_teleop")
        self._topic = topic
        self._require_valid_odom = require_valid_odom
        self._fixed_speed = fixed_speed
        if require_protocol43 and require_protocol5:
            raise ValueError("Protocol 4.3 and Protocol 5 gates are mutually exclusive")
        self._required_protocol_version = (
            "5.0" if require_protocol5 else "4.3" if require_protocol43 else ""
        )
        self._require_protocol43 = bool(self._required_protocol_version)
        self._control = ControlState(
            linear_speed=linear_speed, angular_speed=angular_speed
        )
        self._publisher = self.create_publisher(Twist, topic, 10)
        self._state_subscriber = self.create_subscription(
            BaseState, "/base/state", self._on_base_state, 20
        )
        self._diagnostic_subscriber = self.create_subscription(
            DiagnosticArray, "/diagnostics", self._on_diagnostics, 20
        )
        self._communication_rearm_publisher = None
        self._link_state_subscriber = None
        if require_protocol5:
            self._communication_rearm_publisher = self.create_publisher(
                UInt64, "/base/communication_rearm_ack", 10
            )
            self._link_state_subscriber = self.create_subscription(
                BaseLinkState, "/base/link_state", self._on_link_state, 20
            )
        self._ultrasonic_subscriber = None
        if self._require_protocol43:
            self._ultrasonic_subscriber = self.create_subscription(
                UltrasonicState,
                "/base/ultrasonic_state",
                self._on_ultrasonic_state,
                20,
            )
        self._publish_timer = self.create_timer(
            1.0 / PUBLISH_RATE_HZ, self._publish_current
        )

        self._snapshot: Optional[StateSnapshot] = None
        self._base_frames = 0
        self._session_ready = False
        self._diagnostic_protocol_version = ""
        self._diagnostic_ultrasonic_ready = False
        self._diagnostic_motion_allowed = False
        self._have_protocol_diagnostic = False
        self._last_diagnostic_monotonic = 0.0
        self._last_crc_errors: Optional[int] = None
        self._crc_increase_times: Deque[float] = deque()
        self._crc_fault_until = 0.0
        self._stop_requested = False
        self._stop_reason = ""
        self._terminal_attrs: Optional[List[object]] = None
        self._last_display = 0.0
        self._last_refusal_notice = 0.0
        self._last_fault_notice = ""
        self._published_zero_frames = 0
        self._ultrasonic_snapshot: Optional[UltrasonicSnapshot] = None
        self._last_rearm_generation: Optional[int] = None

    @property
    def control(self) -> ControlState:
        return self._control

    @property
    def published_zero_frames(self) -> int:
        return self._published_zero_frames

    def request_stop(self, reason: str) -> None:
        self._control = dataclasses.replace(self._control, motion="stop")
        self._stop_requested = True
        self._stop_reason = reason

    def _event(self, text: str) -> None:
        sys.stdout.write("\r\033[2K" + text + "\n")
        sys.stdout.flush()
        self._last_display = 0.0

    def _on_base_state(self, message: BaseState) -> None:
        now = time.monotonic()
        self._snapshot = snapshot_from_message(message, now)
        self._base_frames += 1
        reasons = blocking_state_reasons(
            self._snapshot, self._require_valid_odom
        )
        if reasons and self._control.motion != "stop":
            self._control = dataclasses.replace(self._control, motion="stop")
            text = ", ".join(reasons)
            if text != self._last_fault_notice:
                self._event(f"[安全停车] 下位机报告真实故障：{text}")
                self._last_fault_notice = text

        if self._require_protocol43 and self._control.motion != "stop":
            reasons = self._protocol43_interlocks(self._control.motion)
            if reasons:
                self._control = dataclasses.replace(self._control, motion="stop")
                text = ", ".join(reasons)
                if text != self._last_fault_notice:
                    self._event(
                        f"[Protocol {self._required_protocol_version}安全停车] {text}"
                    )
                    self._last_fault_notice = text

        if lower_controller_rejected(self._snapshot) and now - self._last_refusal_notice >= 2.0:
            self._event(
                "[下位机拒绝] CMD_VEL已收到，但未进入VELOCITY模式。\n"
                f"safety_state={self._snapshot.safety_state}"
                f"({SAFETY_NAMES.get(self._snapshot.safety_state, 'UNKNOWN')}) "
                f"status_flags=0x{self._snapshot.status_flags:08X} "
                f"control_mode={self._snapshot.control_mode}\n"
                "请检查STM32安全仲裁和ZLAC使能。"
            )
            self._last_refusal_notice = now

    def _on_diagnostics(self, array: DiagnosticArray) -> None:
        now = time.monotonic()
        for status in array.status:
            name = str(status.name)
            if not is_required_protocol_diagnostic(
                name, self._required_protocol_version
            ):
                continue
            values = _diagnostic_values(status.values)
            self._have_protocol_diagnostic = True
            self._last_diagnostic_monotonic = now
            self._session_ready = values.get("session_ready", "false").lower() == "true"
            self._diagnostic_protocol_version = values.get("protocol_version", "")
            self._diagnostic_ultrasonic_ready = (
                values.get("ultrasonic_ready", "false").lower() == "true"
            )
            self._diagnostic_motion_allowed = (
                values.get("motion_allowed", "false").lower() == "true"
            )
            try:
                crc_errors = int(values.get("parser_crc_errors", "0"))
            except ValueError:
                crc_errors = 0
            if self._last_crc_errors is not None and crc_errors > self._last_crc_errors:
                self._crc_increase_times.append(now)
            self._last_crc_errors = crc_errors
            while self._crc_increase_times and now - self._crc_increase_times[0] > 2.0:
                self._crc_increase_times.popleft()
            if len(self._crc_increase_times) >= 3:
                self._crc_fault_until = now + 3.0
                if self._control.motion != "stop":
                    self._control = dataclasses.replace(self._control, motion="stop")
                    self._event("[安全停车] Protocol CRC错误持续增加。")
            # Force conversion here so Humble's one-byte level representation is
            # covered. ODOM_INVALID is gated from BASE_STATE when requested.
            _diagnostic_level(status.level)

    def _on_link_state(self, message: BaseLinkState) -> None:
        if (
            self._required_protocol_version != "5.0"
            or self._communication_rearm_publisher is None
            or not bool(message.communication_ready)
            or not bool(message.communication_rearm_required)
        ):
            return
        generation = int(message.command_generation)
        if self._last_rearm_generation == generation:
            return
        acknowledgement = UInt64()
        acknowledgement.data = generation
        self._communication_rearm_publisher.publish(acknowledgement)
        self._last_rearm_generation = generation

    def _on_ultrasonic_state(self, message: UltrasonicState) -> None:
        now = time.monotonic()
        self._ultrasonic_snapshot = UltrasonicSnapshot(
            stamp_monotonic=now,
            frame_seq=int(message.frame_seq),
            distance_mm=tuple(int(value) for value in message.distance_mm),
            valid_mask=int(message.valid_mask),
            active_mask=int(message.active_mask),
            stop_mask=int(message.stop_mask),
            hard_stop_mask=int(message.hard_stop_mask),
            fault_mask=int(message.fault_mask),
            safety_state=int(message.safety_state),
        )
        if self._control.motion == "stop":
            return
        reasons = self._protocol43_interlocks(self._control.motion)
        if reasons:
            # Clearing the held key here is essential: after hysteresis clears,
            # this process continues publishing STOP until the user presses a
            # new legal motion key.
            self._control = dataclasses.replace(self._control, motion="stop")
            self._event(
                f"[Protocol {self._required_protocol_version}安全停车] "
                "已清除旧按键命令："
                + ", ".join(reasons)
            )

    def _protocol43_interlocks(
        self, motion: str, require_clear: bool = False
    ) -> List[str]:
        if not self._require_protocol43:
            return []
        now = time.monotonic()
        reasons: List[str] = []
        sample = self._ultrasonic_snapshot
        if sample is None:
            return ["ULTRASONIC_STATE未收到"]
        if now - sample.stamp_monotonic > ULTRASONIC_TIMEOUT_SECONDS:
            reasons.append("ULTRASONIC_STATE超时")
            return reasons
        if self._snapshot is not None:
            if self._snapshot.status_flags & STATUS_ULTRASONIC_STALE:
                reasons.append("ULTRASONIC_STALE")
        if require_clear:
            if sample.valid_mask & ULTRASONIC_ALL_MASK != ULTRASONIC_ALL_MASK:
                reasons.append(f"valid_mask=0x{sample.valid_mask:02X}")
            if sample.stop_mask:
                reasons.append(f"stop_mask=0x{sample.stop_mask:02X}")
            if sample.fault_mask:
                reasons.append(f"fault_mask=0x{sample.fault_mask:02X}")
        else:
            direction_reasons = (
                protocol5_direction_reasons
                if self._required_protocol_version == "5.0"
                else protocol43_direction_reasons
            )
            reasons.extend(direction_reasons(sample, motion))
        return reasons

    def _active_interlocks(
        self, motion: Optional[str] = None, require_clear: bool = False
    ) -> List[str]:
        now = time.monotonic()
        reasons: List[str] = []
        if self._snapshot is None or now - self._snapshot.stamp_monotonic > 0.5:
            reasons.append("BASE_STATE通信丢失")
        else:
            reasons.extend(
                blocking_state_reasons(
                    self._snapshot, self._require_valid_odom
                )
            )
        if self._have_protocol_diagnostic and not self._session_ready:
            reasons.append("session未建立")
        if self._have_protocol_diagnostic and now - self._last_diagnostic_monotonic > 2.0:
            reasons.append("diagnostics超时")
        if now < self._crc_fault_until:
            reasons.append("Protocol CRC持续错误")
        if self._require_protocol43:
            if self._diagnostic_protocol_version != self._required_protocol_version:
                reasons.append(
                    f"protocol_version不是{self._required_protocol_version}"
                )
            reasons.extend(
                self._protocol43_interlocks(
                    motion or self._control.motion,
                    require_clear=require_clear,
                )
            )
            if require_clear and not self._diagnostic_ultrasonic_ready:
                reasons.append("ultrasonic_ready=false")
            if require_clear and not self._diagnostic_motion_allowed:
                reasons.append("motion_allowed=false")
        return reasons

    def _publish_current(self) -> None:
        vx, wz = self._control.command()
        message = Twist()
        message.linear.x = vx
        message.angular.z = wz
        self._publisher.publish(message)
        if vx == 0.0 and wz == 0.0:
            self._published_zero_frames += 1

    def _publish_zero_now(self) -> None:
        message = Twist()
        self._publisher.publish(message)
        self._published_zero_frames += 1

    def wait_for_link(self, timeout_seconds: float = 12.0) -> bool:
        self._control = dataclasses.replace(self._control, motion="stop")
        deadline = time.monotonic() + timeout_seconds
        stable_since: Optional[float] = None
        while rclpy.ok() and time.monotonic() < deadline and not self._stop_requested:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            ready = (
                self._snapshot is not None
                and self._base_frames >= 3
                and self._have_protocol_diagnostic
                and self._session_ready
                and not blocking_state_reasons(
                    self._snapshot, self._require_valid_odom
                )
                and now >= self._crc_fault_until
                and not self._active_interlocks("stop", require_clear=True)
            )
            if ready:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= 0.5:
                    if self._snapshot.status_flags & STATUS_ODOM_INVALID:
                        self._event(
                            "[WARN] Protocol 4.1尚无里程计，"
                            "人工速度控制仍可使用。"
                        )
                    if self._snapshot.safety_state == 6:
                        self._event(
                            "[WARN] STM32当前为DISABLED；VELOCITY命令应触发"
                            "下位机使能，"
                            "若仍不应用速度将持续显示拒绝状态。"
                        )
                    return True
            else:
                stable_since = None
        reasons = self._active_interlocks()
        if self._snapshot is not None:
            reasons.extend(
                blocking_state_reasons(
                    self._snapshot, self._require_valid_odom
                )
            )
        self._event(
            "[拒绝] Protocol 4启动检查失败："
            + ", ".join(sorted(set(reasons)))
        )
        return False

    def _print_help(self) -> None:
        print("Protocol 4安全键盘控制")
        print("----------------------------")
        print("W 前进    S 后退")
        print("A 左转    D 右转")
        if self._require_protocol43:
            print("E 前进右转（固定低速混合命令，四路保护）")
            if self._required_protocol_version == "5.0":
                print("S 反向（当前无已验证后向安全源，将被拒绝）")
        print("Space/X 停车")
        if self._require_protocol43:
            print(
                f"Protocol {self._required_protocol_version}模式只使用Space停车；"
                "X不作为验收按键"
            )
        if self._fixed_speed:
            print("速度已锁定，R/F/T/G不会改变速度")
        else:
            print("R/F 调整线速度")
            print("T/G 调整角速度")
        print("Q 退出")
        print("")

    def _render(self, force: bool = False) -> None:
        now = time.monotonic()
        if not force and now - self._last_display < 1.0 / DISPLAY_RATE_HZ:
            return
        vx, wz = self._control.command()
        if self._snapshot is None:
            state_text = "BASE_STATE=等待中"
        else:
            sample = self._snapshot
            state_text = (
                f"cmd=({sample.vx_command_mm_s},{sample.wz_command_mrad_s}) "
                f"applied=({sample.vx_applied_mm_s},{sample.wz_applied_mrad_s}) "
                f"actual=({sample.vx_actual_mm_s},{sample.wz_actual_mrad_s}) "
                f"wheel=({sample.left_velocity_mm_s},{sample.right_velocity_mm_s}) "
                f"mode={sample.control_mode} "
                f"safety={sample.safety_state}"
                f"({SAFETY_NAMES.get(sample.safety_state, 'UNKNOWN')}) "
                f"flags=0x{sample.status_flags:08X} age={sample.cmd_age_ms}ms"
            )
        if self._require_protocol43:
            if self._ultrasonic_snapshot is None:
                state_text += " | ultrasonic=等待中"
            else:
                ultrasonic = self._ultrasonic_snapshot
                distances = ",".join(str(value) for value in ultrasonic.distance_mm)
                state_text += (
                    f" | us_mm=[{distances}] valid=0x{ultrasonic.valid_mask:02X}"
                    f" active=0x{ultrasonic.active_mask:02X}"
                    f" stop=0x{ultrasonic.stop_mask:02X}"
                    f" fault=0x{ultrasonic.fault_mask:02X}"
                )
        line = (
            f"linear_speed={self._control.linear_speed:.2f}m/s "
            f"angular_speed={self._control.angular_speed:.2f}rad/s "
            f"command=({vx:+.2f},{wz:+.2f}) | {state_text}"
        )
        sys.stdout.write("\r\033[2K" + line)
        sys.stdout.flush()
        self._last_display = now

    def _handle_key(self, key: str) -> None:
        if self._require_protocol43 and key.lower() == "x":
            self._event(
                f"[Protocol {self._required_protocol_version}] 请使用Space停车。"
            )
            return
        if self._fixed_speed and key.lower() in ("r", "f", "t", "g"):
            self._event("[固定低速] 当前模式不允许调整速度。")
            return
        candidate = interpret_key(
            key,
            self._control,
            allow_protocol43_mixed=self._require_protocol43,
        )
        if candidate.quit_requested:
            self.request_stop("Q")
            return
        if candidate.motion != "stop" and candidate.command() != (0.0, 0.0):
            reasons = self._active_interlocks(candidate.motion)
            if reasons:
                self._control = dataclasses.replace(candidate, motion="stop")
                self._event("[拒绝] 当前不允许非零速度：" + ", ".join(reasons))
                return
        self._control = candidate
        self._render(force=True)

    def _install_terminal(self) -> None:
        if not sys.stdin.isatty():
            raise RuntimeError("stdin不是TTY；请从SSH交互终端运行")
        self._terminal_attrs = termios.tcgetattr(sys.stdin.fileno())
        tty.setcbreak(sys.stdin.fileno())

    def _restore_terminal(self) -> None:
        if self._terminal_attrs is not None:
            attributes = self._terminal_attrs
            self._terminal_attrs = None
            try:
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, attributes)
            except (OSError, termios.error) as error:
                print(f"\n[WARN] 无法恢复终端设置：{error}", file=sys.stderr)

    def zero_burst(self) -> None:
        self._control = dataclasses.replace(self._control, motion="stop")
        for _ in range(ZERO_BURST_FRAMES):
            if not rclpy.ok():
                break
            self._publish_zero_now()
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(1.0 / PUBLISH_RATE_HZ)

    def run(self) -> int:
        if not self.wait_for_link():
            self.zero_burst()
            return 1
        self._print_help()
        self._install_terminal()
        try:
            self._render(force=True)
            while rclpy.ok() and not self._stop_requested:
                readable, _, _ = select.select([sys.stdin], [], [], 0.02)
                if readable:
                    data = os.read(sys.stdin.fileno(), 1)
                    if not data:
                        self.request_stop("stdin关闭")
                        break
                    self._handle_key(data.decode(errors="ignore"))
                rclpy.spin_once(self, timeout_sec=0.0)
                reasons = self._active_interlocks(self._control.motion)
                if reasons and self._control.motion != "stop":
                    self._control = dataclasses.replace(self._control, motion="stop")
                    self._event("[安全停车] " + ", ".join(reasons))
                self._render()
        finally:
            self.zero_burst()
            self._restore_terminal()
            sys.stdout.write("\r\033[2K")
            sys.stdout.flush()
        reason = self._stop_reason or "ROS shutdown"
        print(
            f"[STOP] 已连续发送{ZERO_BURST_FRAMES}帧零速度，退出原因：{reason}"
        )
        return 0


def parse_args(arguments: List[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default=DEFAULT_TOPIC)
    parser.add_argument("--linear-speed", type=float, default=DEFAULT_LINEAR_SPEED)
    parser.add_argument("--angular-speed", type=float, default=DEFAULT_ANGULAR_SPEED)
    parser.add_argument(
        "--require-valid-odom",
        action="store_true",
        help="block non-zero motion while ODOM_INVALID is set",
    )
    parser.add_argument(
        "--fixed-speed",
        action="store_true",
        help="ignore R/F/T/G speed adjustment keys",
    )
    parser.add_argument(
        "--require-protocol43",
        action="store_true",
        help=(
            "require fresh four-channel Protocol 4.3 state and apply the "
            "formal direction masks while preserving supervised escape"
        ),
    )
    parser.add_argument(
        "--require-protocol5",
        action="store_true",
        help=(
            "require Protocol 5 four-channel state, use US1/US2 for forward, "
            "and reject reverse without another verified rear safety source"
        ),
    )
    parsed = parser.parse_args(arguments)
    if parsed.require_protocol43 and parsed.require_protocol5:
        parser.error("--require-protocol43 and --require-protocol5 are exclusive")
    if not MIN_LINEAR_SPEED <= parsed.linear_speed <= MAX_LINEAR_SPEED:
        parser.error(
            f"--linear-speed must be in [{MIN_LINEAR_SPEED}, {MAX_LINEAR_SPEED}]"
        )
    if not MIN_ANGULAR_SPEED <= parsed.angular_speed <= MAX_ANGULAR_SPEED:
        parser.error(
            f"--angular-speed must be in [{MIN_ANGULAR_SPEED}, {MAX_ANGULAR_SPEED}]"
        )
    return parsed


def main(args: Optional[List[str]] = None) -> int:
    raw_args = sys.argv if args is None else [sys.argv[0], *args]
    parsed = parse_args(remove_ros_args(args=raw_args)[1:])
    rclpy.init(args=raw_args)
    node = Protocol41KeyboardTeleop(
        parsed.topic,
        parsed.linear_speed,
        parsed.angular_speed,
        require_valid_odom=parsed.require_valid_odom,
        fixed_speed=parsed.fixed_speed,
        require_protocol43=parsed.require_protocol43,
        require_protocol5=parsed.require_protocol5,
    )

    def handle_signal(signum: int, _frame: object) -> None:
        node.request_stop(signal.Signals(signum).name)

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, handle_signal)

    result = 1
    try:
        result = node.run()
    except BaseException as error:  # Always restore TTY and send STOP before surfacing.
        node.request_stop(type(error).__name__)
        try:
            node.zero_burst()
        finally:
            node._restore_terminal()
        print(f"\n[ERROR] 键盘控制异常：{error}", file=sys.stderr)
        result = 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return result


if __name__ == "__main__":
    raise SystemExit(main())
