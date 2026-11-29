#!/usr/bin/env python3
"""Single-action Protocol 4.1 wheels-off bench motion publisher.

This program is deliberately *not* a teleoperation node.  It publishes only
to ``/cmd_vel_protocol41_bench`` and exposes five fixed actions.  Non-zero
speeds and their one-second duration are constants, not command-line or ROS
parameters.

Every non-zero invocation waits for three healthy, stationary BASE_STATE
frames and a healthy base-driver diagnostic before publishing.  Regardless of
normal completion, a safety rejection, an exception, SIGINT, or SIGTERM, the
program then makes a best effort to publish at least ten STOP frames and waits
for stationary BASE_STATE feedback.
"""

from __future__ import annotations

import argparse
import dataclasses
import signal
import sys
import time
from collections import deque
from types import MappingProxyType
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple


BENCH_TOPIC = "/cmd_vel_protocol41_bench"
BASE_STATE_TOPIC = "/base/state"
DIAGNOSTICS_TOPIC = "/diagnostics"

PUBLISH_HZ = 20.0
PUBLISH_PERIOD_S = 1.0 / PUBLISH_HZ
ACTION_DURATION_S = 1.0
ACTION_FRAME_COUNT = int(PUBLISH_HZ * ACTION_DURATION_S)
MINIMUM_STOP_FRAMES = 10
STOP_ZERO_STREAK = 3

BASE_STATE_TIMEOUT_S = 0.5
DIAGNOSTIC_TIMEOUT_S = 2.5
PREFLIGHT_TIMEOUT_S = 8.0
STOP_CONFIRM_TIMEOUT_S = 2.0
MOTOR_ENABLE_GRACE_S = 0.30

COMMAND_ZERO_TOLERANCE = 2
APPLIED_ZERO_TOLERANCE = 3
ACTUAL_ZERO_TOLERANCE = 10
WHEEL_ZERO_TOLERANCE = 10
DIRECTION_DEADBAND = 3

MODE_STOP = 0
SAFETY_NORMAL = 0
SAFETY_DISABLED = 6

STATUS_CMD_TIMEOUT = 1 << 1
STATUS_COMM_HARD_TIMEOUT = 1 << 2
STATUS_ESTOP_ACTIVE = 1 << 3
STATUS_ULTRASONIC_STOP = 1 << 5
STATUS_ULTRASONIC_FAULT = 1 << 6
STATUS_LEFT_ENCODER_FAULT = 1 << 7
STATUS_RIGHT_ENCODER_FAULT = 1 << 8
STATUS_LEFT_DRIVER_FAULT = 1 << 9
STATUS_RIGHT_DRIVER_FAULT = 1 << 10
STATUS_OVERCURRENT = 1 << 11
STATUS_UNDERVOLTAGE = 1 << 12
STATUS_OVERTEMP = 1 << 13
STATUS_CRC_ERROR_RECENT = 1 << 14
STATUS_FRAME_ERROR_RECENT = 1 << 15
STATUS_ODOM_INVALID = 1 << 16
STATUS_COMMAND_REJECTED = 1 << 19

BLOCKING_STATUS_FLAGS: Mapping[int, str] = MappingProxyType(
    {
        STATUS_CMD_TIMEOUT: "CMD_TIMEOUT",
        STATUS_COMM_HARD_TIMEOUT: "COMM_HARD_TIMEOUT",
        STATUS_ESTOP_ACTIVE: "ESTOP_ACTIVE",
        STATUS_ULTRASONIC_STOP: "ULTRASONIC_STOP",
        STATUS_ULTRASONIC_FAULT: "ULTRASONIC_FAULT",
        STATUS_LEFT_ENCODER_FAULT: "LEFT_ENCODER_FAULT",
        STATUS_RIGHT_ENCODER_FAULT: "RIGHT_ENCODER_FAULT",
        STATUS_LEFT_DRIVER_FAULT: "LEFT_DRIVER_FAULT",
        STATUS_RIGHT_DRIVER_FAULT: "RIGHT_DRIVER_FAULT",
        STATUS_OVERCURRENT: "OVERCURRENT",
        STATUS_UNDERVOLTAGE: "UNDERVOLTAGE",
        STATUS_OVERTEMP: "OVERTEMP",
        STATUS_CRC_ERROR_RECENT: "CRC_ERROR_RECENT",
        STATUS_FRAME_ERROR_RECENT: "FRAME_ERROR_RECENT",
        STATUS_COMMAND_REJECTED: "COMMAND_REJECTED",
    }
)

FORBIDDEN_VELOCITY_TOPICS: Tuple[str, ...] = (
    "/cmd_vel",
    "/cmd_vel_real_test",
    "/cmd_vel_teleop",
    "/cmd_vel_task",
    "/cmd_vel_nav",
    "/cmd_vel_selected",
    "/cmd_vel_final",
)


@dataclasses.dataclass(frozen=True)
class ActionSpec:
    linear_x: float
    angular_z: float

    @property
    def vx_mm_s(self) -> int:
        return int(round(self.linear_x * 1000.0))

    @property
    def wz_mrad_s(self) -> int:
        return int(round(self.angular_z * 1000.0))


ACTIONS: Mapping[str, ActionSpec] = MappingProxyType(
    {
        "stop": ActionSpec(0.0, 0.0),
        "forward": ActionSpec(+0.03, 0.0),
        "reverse": ActionSpec(-0.03, 0.0),
        "rotate_left": ActionSpec(0.0, +0.08),
        "rotate_right": ActionSpec(0.0, -0.08),
    }
)


@dataclasses.dataclass(frozen=True)
class BaseStateSnapshot:
    received_at: float
    frame_seq: int
    boot_id: int
    session_id_echo: int
    cmd_seq_echo: int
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
class DiagnosticHealth:
    received_at: float
    transport_connected: Optional[bool]
    session_ready: Optional[bool]
    parser_crc_errors: Optional[int]
    invalid_datagrams: Optional[int]
    unexpected_udp_sources: Optional[int]
    level: int
    message: str


@dataclasses.dataclass
class StopSequencer:
    """Pure bookkeeping for the minimum STOP and feedback requirements."""

    frames_sent: int = 0
    zero_feedback_streak: int = 0

    def record_publish(self) -> None:
        self.frames_sent += 1

    def record_feedback(self, snapshot: BaseStateSnapshot) -> None:
        if stop_feedback_reasons(snapshot):
            self.zero_feedback_streak = 0
        else:
            self.zero_feedback_streak += 1

    @property
    def complete(self) -> bool:
        return (
            self.frames_sent >= MINIMUM_STOP_FRAMES
            and self.zero_feedback_streak >= STOP_ZERO_STREAK
        )


class SafetyAbort(RuntimeError):
    """Raised when a condition requires an immediate transition to STOP."""


def snapshot_from_message(message: object, received_at: float) -> BaseStateSnapshot:
    """Copy the safety-relevant fields from a washbot_msgs/BaseState message."""
    return BaseStateSnapshot(
        received_at=received_at,
        frame_seq=int(getattr(message, "frame_seq")),
        boot_id=int(getattr(message, "boot_id")),
        session_id_echo=int(getattr(message, "session_id_echo")),
        cmd_seq_echo=int(getattr(message, "cmd_seq_echo")),
        vx_command_mm_s=int(getattr(message, "vx_command_mm_s")),
        wz_command_mrad_s=int(getattr(message, "wz_command_mrad_s")),
        vx_applied_mm_s=int(getattr(message, "vx_applied_mm_s")),
        wz_applied_mrad_s=int(getattr(message, "wz_applied_mrad_s")),
        vx_actual_mm_s=int(getattr(message, "vx_actual_mm_s")),
        wz_actual_mrad_s=int(getattr(message, "wz_actual_mrad_s")),
        left_velocity_mm_s=int(getattr(message, "left_velocity_mm_s")),
        right_velocity_mm_s=int(getattr(message, "right_velocity_mm_s")),
        control_mode=int(getattr(message, "control_mode")),
        safety_state=int(getattr(message, "safety_state")),
        status_flags=int(getattr(message, "status_flags")),
    )


def _parse_bool(value: Optional[str]) -> Optional[bool]:
    if value is None:
        return None
    normalized = value.strip().lower()
    if normalized == "true":
        return True
    if normalized == "false":
        return False
    return None


def _parse_nonnegative_int(value: Optional[str]) -> Optional[int]:
    if value is None:
        return None
    try:
        parsed = int(value, 0)
    except (TypeError, ValueError):
        return None
    return parsed if parsed >= 0 else None


def _diagnostic_level(value: object) -> int:
    """Normalize diagnostic_msgs/DiagnosticStatus.level across ROS mappings."""
    if isinstance(value, memoryview):
        value = value.tobytes()
    if isinstance(value, (bytes, bytearray)):
        return bytes(value)[0] if len(value) == 1 else 2
    try:
        return int(value)
    except (TypeError, ValueError):
        return 2


def diagnostic_health_from_array(
    message: object, received_at: float
) -> Optional[DiagnosticHealth]:
    """Extract the base-driver status from a DiagnosticArray-like object."""
    candidates = [
        status
        for status in getattr(message, "status", ())
        if str(getattr(status, "name", "")).startswith(
            "washbot_base_driver/protocol"
        )
    ]
    if not candidates:
        return None
    status = candidates[-1]
    values = {
        str(getattr(pair, "key", "")): str(getattr(pair, "value", ""))
        for pair in getattr(status, "values", ())
    }
    return DiagnosticHealth(
        received_at=received_at,
        transport_connected=_parse_bool(values.get("transport_connected")),
        session_ready=_parse_bool(values.get("session_ready")),
        parser_crc_errors=_parse_nonnegative_int(
            values.get("parser_crc_errors")
        ),
        invalid_datagrams=_parse_nonnegative_int(values.get("invalid_datagrams")),
        unexpected_udp_sources=_parse_nonnegative_int(
            values.get("unexpected_udp_sources")
        ),
        level=_diagnostic_level(getattr(status, "level", 2)),
        message=str(getattr(status, "message", "")),
    )


def _unique(reasons: Iterable[str]) -> List[str]:
    return list(dict.fromkeys(reasons))


def state_fault_reasons(
    snapshot: BaseStateSnapshot, *, allow_disabled: bool = False
) -> List[str]:
    reasons: List[str] = []
    if snapshot.session_id_echo == 0:
        reasons.append("BASE_STATE session_id_echo为0")
    safety_allowed = snapshot.safety_state == SAFETY_NORMAL or (
        allow_disabled and snapshot.safety_state == SAFETY_DISABLED
    )
    if not safety_allowed:
        reasons.append(f"safety_state={snapshot.safety_state}，不是NORMAL")
    for bit, name in BLOCKING_STATUS_FLAGS.items():
        if snapshot.status_flags & bit:
            reasons.append(f"status_flags包含{name}")
    return reasons


def stop_feedback_reasons(snapshot: BaseStateSnapshot) -> List[str]:
    fields = (
        ("vx_command", snapshot.vx_command_mm_s, COMMAND_ZERO_TOLERANCE),
        ("wz_command", snapshot.wz_command_mrad_s, COMMAND_ZERO_TOLERANCE),
        ("vx_applied", snapshot.vx_applied_mm_s, APPLIED_ZERO_TOLERANCE),
        ("wz_applied", snapshot.wz_applied_mrad_s, APPLIED_ZERO_TOLERANCE),
        ("vx_actual", snapshot.vx_actual_mm_s, ACTUAL_ZERO_TOLERANCE),
        ("wz_actual", snapshot.wz_actual_mrad_s, ACTUAL_ZERO_TOLERANCE),
        ("left_velocity", snapshot.left_velocity_mm_s, WHEEL_ZERO_TOLERANCE),
        ("right_velocity", snapshot.right_velocity_mm_s, WHEEL_ZERO_TOLERANCE),
    )
    return [
        f"{name}={value}未回零"
        for name, value, tolerance in fields
        if abs(value) > tolerance
    ]


def diagnostic_reasons(
    health: Optional[DiagnosticHealth],
    now: float,
    *,
    require_zero_counters: bool,
    counter_baseline: Optional[DiagnosticHealth] = None,
) -> List[str]:
    if health is None:
        return ["尚未收到base_driver诊断"]
    reasons: List[str] = []
    if now - health.received_at > DIAGNOSTIC_TIMEOUT_S:
        reasons.append("base_driver诊断超时")
    if health.transport_connected is not True:
        reasons.append("transport_connected不为true")
    if health.session_ready is not True:
        reasons.append("session_ready不为true")

    counters = (
        ("parser_crc_errors", health.parser_crc_errors),
        ("invalid_datagrams", health.invalid_datagrams),
        ("unexpected_udp_sources", health.unexpected_udp_sources),
    )
    for name, value in counters:
        if value is None:
            reasons.append(f"诊断缺少或无法解析{name}")
        elif require_zero_counters and value != 0:
            reasons.append(f"{name}={value}，预检要求为0")

    if counter_baseline is not None:
        for name, value in counters:
            baseline = getattr(counter_baseline, name)
            if value is not None and baseline is not None and value > baseline:
                reasons.append(f"{name}从{baseline}增加到{value}")
    return reasons


def preflight_reasons(
    samples: Sequence[BaseStateSnapshot],
    health: Optional[DiagnosticHealth],
    now: float,
) -> List[str]:
    reasons: List[str] = []
    if len(samples) < 3:
        reasons.append(f"BASE_STATE不足3帧（当前{len(samples)}帧）")
    else:
        recent = samples[-3:]
        if now - recent[-1].received_at > BASE_STATE_TIMEOUT_S:
            reasons.append("BASE_STATE超过500ms未更新")
        for index in range(1, len(recent)):
            if recent[index].received_at - recent[index - 1].received_at > BASE_STATE_TIMEOUT_S:
                reasons.append("最近3帧BASE_STATE不连续")
                break
        for sample in recent:
            # Basic Protocol 4.1 reports DISABLED while a STOP command keeps
            # motor output off.  That is an acceptable stationary preflight
            # state; a non-zero action must transition to NORMAL immediately.
            reasons.extend(state_fault_reasons(sample, allow_disabled=True))
            reasons.extend(stop_feedback_reasons(sample))
            if sample.control_mode != MODE_STOP:
                reasons.append(f"control_mode={sample.control_mode}，预检要求STOP")
    reasons.extend(
        diagnostic_reasons(health, now, require_zero_counters=True)
    )
    return _unique(reasons)


def runtime_link_reasons(
    latest: Optional[BaseStateSnapshot],
    health: Optional[DiagnosticHealth],
    baseline: Optional[DiagnosticHealth],
    now: float,
    *,
    allow_disabled: bool = False,
) -> List[str]:
    if latest is None:
        reasons = ["没有BASE_STATE"]
    else:
        reasons = state_fault_reasons(latest, allow_disabled=allow_disabled)
        if now - latest.received_at > BASE_STATE_TIMEOUT_S:
            reasons.append("BASE_STATE超过500ms未更新")
    reasons.extend(
        diagnostic_reasons(
            health,
            now,
            require_zero_counters=False,
            counter_baseline=baseline,
        )
    )
    return _unique(reasons)


def command_applied_reasons(
    action: str, snapshot: BaseStateSnapshot
) -> List[str]:
    spec = ACTIONS[action]
    reasons: List[str] = []
    expected = (
        ("vx_command", snapshot.vx_command_mm_s, spec.vx_mm_s, 2),
        ("wz_command", snapshot.wz_command_mrad_s, spec.wz_mrad_s, 2),
        ("vx_applied", snapshot.vx_applied_mm_s, spec.vx_mm_s, 5),
        ("wz_applied", snapshot.wz_applied_mrad_s, spec.wz_mrad_s, 5),
    )
    for name, actual, target, tolerance in expected:
        if abs(actual - target) > tolerance:
            reasons.append(f"{name}={actual}，期望{target}")
    return reasons


def direction_reasons(action: str, snapshot: BaseStateSnapshot) -> List[str]:
    """Return only clear wrong-sign or gross overspeed observations."""
    reasons: List[str] = []
    if abs(snapshot.vx_actual_mm_s) > 100:
        reasons.append(f"vx_actual={snapshot.vx_actual_mm_s}mm/s超过架空测试范围")
    if abs(snapshot.wz_actual_mrad_s) > 200:
        reasons.append(
            f"wz_actual={snapshot.wz_actual_mrad_s}mrad/s超过架空测试范围"
        )
    if abs(snapshot.left_velocity_mm_s) > 100:
        reasons.append(
            f"left_velocity={snapshot.left_velocity_mm_s}mm/s超过架空测试范围"
        )
    if abs(snapshot.right_velocity_mm_s) > 100:
        reasons.append(
            f"right_velocity={snapshot.right_velocity_mm_s}mm/s超过架空测试范围"
        )

    left = snapshot.left_velocity_mm_s
    right = snapshot.right_velocity_mm_s
    if action == "forward":
        if left < -DIRECTION_DEADBAND or right < -DIRECTION_DEADBAND:
            reasons.append(f"前进方向异常：left={left}, right={right}")
    elif action == "reverse":
        if left > DIRECTION_DEADBAND or right > DIRECTION_DEADBAND:
            reasons.append(f"后退方向异常：left={left}, right={right}")
    elif action == "rotate_left":
        if left > DIRECTION_DEADBAND or right < -DIRECTION_DEADBAND:
            reasons.append(f"左转方向异常：left={left}, right={right}")
    elif action == "rotate_right":
        if left < -DIRECTION_DEADBAND or right > DIRECTION_DEADBAND:
            reasons.append(f"右转方向异常：left={left}, right={right}")
    return reasons


def motion_evidence_reasons(
    action: str, samples: Sequence[BaseStateSnapshot]
) -> List[str]:
    """Verify that command, applied, actual, and wheel feedback were observed."""
    if action == "stop":
        return []
    if not samples:
        return ["动作期间没有收到BASE_STATE"]

    spec = ACTIONS[action]
    reasons: List[str] = []
    if not any(
        abs(sample.vx_command_mm_s - spec.vx_mm_s) <= 2
        and abs(sample.wz_command_mrad_s - spec.wz_mrad_s) <= 2
        for sample in samples
    ):
        reasons.append("BASE_STATE未回显目标command")
    if not any(
        abs(sample.vx_applied_mm_s - spec.vx_mm_s) <= 5
        and abs(sample.wz_applied_mrad_s - spec.wz_mrad_s) <= 5
        for sample in samples
    ):
        reasons.append("BASE_STATE未回显目标applied")

    if action == "forward":
        actual_seen = any(s.vx_actual_mm_s > DIRECTION_DEADBAND for s in samples)
        wheels_seen = any(
            s.left_velocity_mm_s > DIRECTION_DEADBAND
            and s.right_velocity_mm_s > DIRECTION_DEADBAND
            for s in samples
        )
    elif action == "reverse":
        actual_seen = any(s.vx_actual_mm_s < -DIRECTION_DEADBAND for s in samples)
        wheels_seen = any(
            s.left_velocity_mm_s < -DIRECTION_DEADBAND
            and s.right_velocity_mm_s < -DIRECTION_DEADBAND
            for s in samples
        )
    elif action == "rotate_left":
        actual_seen = any(s.wz_actual_mrad_s > DIRECTION_DEADBAND for s in samples)
        wheels_seen = any(
            s.left_velocity_mm_s < -DIRECTION_DEADBAND
            and s.right_velocity_mm_s > DIRECTION_DEADBAND
            for s in samples
        )
    else:  # rotate_right
        actual_seen = any(s.wz_actual_mrad_s < -DIRECTION_DEADBAND for s in samples)
        wheels_seen = any(
            s.left_velocity_mm_s > DIRECTION_DEADBAND
            and s.right_velocity_mm_s < -DIRECTION_DEADBAND
            for s in samples
        )
    if not actual_seen:
        reasons.append("BASE_STATE未观察到期望actual方向")
    if not wheels_seen:
        reasons.append("BASE_STATE未观察到期望左右轮方向")
    return reasons


def publisher_conflict_reasons(
    publisher_nodes: Mapping[str, Sequence[str]], own_node_name: str
) -> List[str]:
    """Pure graph-policy check used by the ROS node and unit tests."""
    reasons: List[str] = []
    for topic in FORBIDDEN_VELOCITY_TOPICS:
        nodes = tuple(publisher_nodes.get(topic, ()))
        if nodes:
            reasons.append(f"{topic}存在发布者：{', '.join(nodes)}")
    bench_nodes = tuple(publisher_nodes.get(BENCH_TOPIC, ()))
    other_bench_nodes = [name for name in bench_nodes if name != own_node_name]
    own_count = sum(name == own_node_name for name in bench_nodes)
    if other_bench_nodes or own_count > 1:
        names = other_bench_nodes or [own_node_name] * own_count
        reasons.append(f"{BENCH_TOPIC}存在其他发布者：{', '.join(names)}")
    return reasons


def format_state(snapshot: BaseStateSnapshot) -> str:
    return (
        f"vx_command={snapshot.vx_command_mm_s}mm/s "
        f"wz_command={snapshot.wz_command_mrad_s}mrad/s "
        f"vx_applied={snapshot.vx_applied_mm_s}mm/s "
        f"wz_applied={snapshot.wz_applied_mrad_s}mrad/s "
        f"vx_actual={snapshot.vx_actual_mm_s}mm/s "
        f"wz_actual={snapshot.wz_actual_mrad_s}mrad/s "
        f"left_velocity={snapshot.left_velocity_mm_s}mm/s "
        f"right_velocity={snapshot.right_velocity_mm_s}mm/s "
        f"control_mode={snapshot.control_mode} "
        f"safety_state={snapshot.safety_state} "
        f"status_flags=0x{snapshot.status_flags:08X}"
    )


def _build_ros_node_class() -> Tuple[object, object]:
    """Import ROS lazily so pure policy tests do not require a sourced ROS tree."""
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from washbot_msgs.msg import BaseState

    class Protocol41BenchMotionNode(Node):
        def __init__(self) -> None:
            # Ignore global remapping/parameter arguments: the bench topics and
            # limits are an intentionally fixed safety contract.
            super().__init__(
                "protocol41_bench_motion",
                use_global_arguments=False,
            )
            self._publisher = self.create_publisher(Twist, BENCH_TOPIC, 10)
            self._base_subscription = self.create_subscription(
                BaseState, BASE_STATE_TOPIC, self._on_base_state, 20
            )
            self._diagnostic_subscription = self.create_subscription(
                DiagnosticArray,
                DIAGNOSTICS_TOPIC,
                self._on_diagnostics,
                10,
            )
            self._states: deque[BaseStateSnapshot] = deque(maxlen=40)
            self._health: Optional[DiagnosticHealth] = None
            self._state_counter = 0
            self._display_live_state = False
            self._active_samples: List[BaseStateSnapshot] = []
            self._abort_reason: Optional[str] = None
            self._stop_already_attempted = False

            resolved_topic = getattr(self._publisher, "topic_name", BENCH_TOPIC)
            if resolved_topic != BENCH_TOPIC:
                raise RuntimeError(
                    f"专用话题被重映射为{resolved_topic}，拒绝启动"
                )

        def _on_base_state(self, message: object) -> None:
            sample = snapshot_from_message(message, time.monotonic())
            self._states.append(sample)
            self._state_counter += 1
            if self._display_live_state:
                self.get_logger().info(format_state(sample))
            if self._active_samples is not None:
                self._active_samples.append(sample)

        def _on_diagnostics(self, message: object) -> None:
            health = diagnostic_health_from_array(message, time.monotonic())
            if health is not None:
                self._health = health

        def request_abort(self, reason: str) -> None:
            if self._abort_reason is None:
                self._abort_reason = reason
                self.get_logger().error(f"收到{reason}，立即进入STOP流程")

        def _publisher_map(self) -> Dict[str, Sequence[str]]:
            result: Dict[str, Sequence[str]] = {}
            for topic in (*FORBIDDEN_VELOCITY_TOPICS, BENCH_TOPIC):
                try:
                    infos = self.get_publishers_info_by_topic(topic)
                except Exception as exc:  # graph introspection itself is safety relevant
                    raise SafetyAbort(f"无法检查{topic}发布者：{exc}") from exc
                result[topic] = tuple(
                    f"{getattr(info, 'node_namespace', '/')}/"
                    f"{getattr(info, 'node_name', '?')}".replace("//", "/")
                    for info in infos
                )
            return result

        def _graph_reasons(self) -> List[str]:
            own = f"{self.get_namespace()}/{self.get_name()}".replace("//", "/")
            return publisher_conflict_reasons(self._publisher_map(), own)

        def _spin_once(self, timeout_s: float) -> None:
            if not rclpy.ok():
                raise SafetyAbort("ROS上下文已停止")
            rclpy.spin_once(self, timeout_sec=max(0.0, timeout_s))

        def _publish(self, spec: ActionSpec) -> None:
            message = Twist()
            message.linear.x = spec.linear_x
            message.linear.y = 0.0
            message.linear.z = 0.0
            message.angular.x = 0.0
            message.angular.y = 0.0
            message.angular.z = spec.angular_z
            self._publisher.publish(message)

        def _raise_if_abort_requested(self) -> None:
            if self._abort_reason is not None:
                raise SafetyAbort(self._abort_reason)

        def _wait_for_preflight(self) -> DiagnosticHealth:
            deadline = time.monotonic() + PREFLIGHT_TIMEOUT_S
            last_reasons: List[str] = []
            while time.monotonic() < deadline:
                self._raise_if_abort_requested()
                self._spin_once(0.05)
                graph_reasons = self._graph_reasons()
                if graph_reasons:
                    raise SafetyAbort("；".join(graph_reasons))
                now = time.monotonic()
                last_reasons = preflight_reasons(
                    tuple(self._states), self._health, now
                )
                enough_inputs = len(self._states) >= 3 and self._health is not None
                if enough_inputs and not last_reasons:
                    latest = self._states[-1]
                    self.get_logger().info("连续3帧零速BASE_STATE与诊断预检通过")
                    self.get_logger().info(format_state(latest))
                    if latest.status_flags & STATUS_ODOM_INVALID:
                        self.get_logger().warning(
                            "Protocol 4.1尚无里程计，人工速度控制仍可使用。"
                        )
                    assert self._health is not None
                    return self._health
                if enough_inputs and last_reasons:
                    raise SafetyAbort("预检拒绝：" + "；".join(last_reasons))
            detail = "；".join(last_reasons) if last_reasons else "无状态数据"
            raise SafetyAbort(f"预检等待超时：{detail}")

        def _runtime_safety_check(
            self,
            baseline: DiagnosticHealth,
            *,
            allow_disabled: bool = False,
        ) -> None:
            self._raise_if_abort_requested()
            latest = self._states[-1] if self._states else None
            reasons = runtime_link_reasons(
                latest,
                self._health,
                baseline,
                time.monotonic(),
                allow_disabled=allow_disabled,
            )
            reasons.extend(self._graph_reasons())
            if reasons:
                raise SafetyAbort("；".join(_unique(reasons)))

        def _run_nonzero_action(
            self, action: str, baseline: DiagnosticHealth
        ) -> List[str]:
            spec = ACTIONS[action]
            self._active_samples = []
            self._display_live_state = True
            previous_state_counter = self._state_counter
            command_mismatch_streak = 0
            direction_error_streak = 0
            normal_seen = False
            start = time.monotonic()

            def check_runtime() -> None:
                nonlocal normal_seen
                if self._states and self._states[-1].safety_state == SAFETY_NORMAL:
                    normal_seen = True
                enabling = (
                    not normal_seen
                    and time.monotonic() - start <= MOTOR_ENABLE_GRACE_S
                )
                self._runtime_safety_check(
                    baseline, allow_disabled=enabling
                )

            self.get_logger().warning(
                f"开始{action}：linear.x={spec.linear_x:+.2f}m/s，"
                f"angular.z={spec.angular_z:+.2f}rad/s，持续1.0秒"
            )
            for frame_index in range(ACTION_FRAME_COUNT):
                check_runtime()
                self._publish(spec)
                cycle_end = start + (frame_index + 1) * PUBLISH_PERIOD_S
                while time.monotonic() < cycle_end:
                    self._spin_once(min(0.02, cycle_end - time.monotonic()))
                    check_runtime()
                    if self._state_counter == previous_state_counter:
                        continue
                    previous_state_counter = self._state_counter
                    latest = self._states[-1]
                    elapsed = time.monotonic() - start
                    if elapsed >= 0.25:
                        mismatch = command_applied_reasons(action, latest)
                        command_mismatch_streak = (
                            command_mismatch_streak + 1 if mismatch else 0
                        )
                        if command_mismatch_streak >= 3:
                            raise SafetyAbort(
                                "command和applied持续明显不一致："
                                + "；".join(mismatch)
                            )
                    direction = direction_reasons(action, latest)
                    direction_error_streak = (
                        direction_error_streak + 1 if direction else 0
                    )
                    if direction_error_streak >= 2:
                        raise SafetyAbort(
                            "轮速方向或幅值异常：" + "；".join(direction)
                        )

            evidence = motion_evidence_reasons(action, self._active_samples)
            if evidence:
                raise SafetyAbort("动作反馈验收失败：" + "；".join(evidence))
            self.get_logger().info(f"{action}动作反馈方向符合预期")
            return evidence

        def best_effort_stop(self, reason: str) -> bool:
            if self._stop_already_attempted:
                return False
            self._stop_already_attempted = True
            self._display_live_state = True
            sequencer = StopSequencer()
            previous_state_counter = self._state_counter
            start = time.monotonic()
            next_publish = start
            deadline = start + STOP_CONFIRM_TIMEOUT_S
            publish_errors = 0
            self.get_logger().warning(
                f"执行STOP（原因：{reason}），至少发送{MINIMUM_STOP_FRAMES}帧"
            )

            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_publish:
                    try:
                        self._publish(ACTIONS["stop"])
                        sequencer.record_publish()
                    except Exception as exc:  # continue trying until the deadline
                        publish_errors += 1
                        self.get_logger().error(f"STOP发布失败：{exc}")
                    next_publish += PUBLISH_PERIOD_S
                try:
                    if rclpy.ok():
                        rclpy.spin_once(
                            self,
                            timeout_sec=max(
                                0.0,
                                min(0.02, next_publish - time.monotonic()),
                            ),
                        )
                except Exception as exc:
                    self.get_logger().error(f"STOP期间ROS处理失败：{exc}")

                if self._state_counter != previous_state_counter:
                    previous_state_counter = self._state_counter
                    sequencer.record_feedback(self._states[-1])
                if sequencer.complete:
                    self.get_logger().info(
                        f"STOP完成：发送{sequencer.frames_sent}帧，"
                        f"连续{sequencer.zero_feedback_streak}帧反馈为零"
                    )
                    return publish_errors == 0

            latest_reasons = (
                stop_feedback_reasons(self._states[-1])
                if self._states
                else ["没有BASE_STATE"]
            )
            self.get_logger().error(
                "警告：无法确认速度已经回到0；"
                f"STOP发送{sequencer.frames_sent}帧；"
                + "；".join(latest_reasons)
            )
            return False

        def execute(self, action: str) -> int:
            failure: Optional[str] = None
            stop_ok = False
            try:
                if action == "stop":
                    self.get_logger().warning("收到立即STOP动作")
                    stop_ok = self.best_effort_stop("立即STOP")
                    if not stop_ok:
                        return 1
                    # A menu/startup STOP doubles as the required stationary
                    # link check, but only after zero frames have already been
                    # sent.  Emergency STOP therefore never waits on health.
                    self._wait_for_preflight()
                    return 0
                else:
                    baseline = self._wait_for_preflight()
                    self._run_nonzero_action(action, baseline)
            except (SafetyAbort, KeyboardInterrupt) as exc:
                failure = str(exc) or exc.__class__.__name__
                self.get_logger().error(f"测试中止：{failure}")
            except Exception as exc:  # preserve STOP on unexpected runtime errors
                failure = f"未处理异常：{exc}"
                self.get_logger().error(failure)
            finally:
                if not self._stop_already_attempted:
                    stop_ok = self.best_effort_stop(failure or f"{action}动作结束")
            return 0 if failure is None and stop_ok else 1

    return rclpy, Protocol41BenchMotionNode


def _argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Protocol 4.1驱动轮架空固定低速单动作测试"
    )
    parser.add_argument(
        "action",
        choices=tuple(ACTIONS),
        help="固定动作；速度、频率和持续时间不可调整",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    raw_args = list(sys.argv if argv is None else (sys.argv[0], *argv))
    try:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.utilities import remove_ros_args
    except ImportError as exc:
        print(f"[错误] ROS 2 Python环境未就绪：{exc}", file=sys.stderr)
        return 2

    non_ros_args = remove_ros_args(args=raw_args)
    parsed = _argument_parser().parse_args(non_ros_args[1:])

    # Do not let rclpy consume SIGINT/SIGTERM before the node has emitted its
    # STOP burst.  Our handlers only request abort; the normal loop performs
    # the best-effort STOP and then exits.
    rclpy.init(args=raw_args, signal_handler_options=SignalHandlerOptions.NO)
    _, node_class = _build_ros_node_class()
    node = node_class()

    previous_handlers: Dict[int, object] = {}

    def handle_signal(signum: int, _frame: object) -> None:
        name = signal.Signals(signum).name
        node.request_abort(name)

    for signum in (signal.SIGINT, signal.SIGTERM):
        previous_handlers[signum] = signal.getsignal(signum)
        signal.signal(signum, handle_signal)

    try:
        return int(node.execute(parsed.action))
    finally:
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
