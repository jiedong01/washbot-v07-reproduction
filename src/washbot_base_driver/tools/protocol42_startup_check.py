#!/usr/bin/env python3
"""Verify a managed Protocol 4.2 base driver through rclpy APIs."""

import argparse
import json
import os
import pathlib
import sys
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from washbot_msgs.msg import BaseState


ODOM_INVALID = 1 << 16
BASIC_FAULT_MASK = (
    (1 << 3)
    | (1 << 7)
    | (1 << 8)
    | (1 << 9)
    | (1 << 10)
    | (1 << 11)
    | (1 << 12)
    | (1 << 13)
    | (1 << 20)
)

EXIT_PROCESS = 20
EXIT_NODE = 21
EXIT_PARAMETER_SERVICE = 22
EXIT_PARAMETER_CALL = 23
EXIT_PARAMETERS = 24
EXIT_BASE_STATE = 25
EXIT_ODOM_VALID = 26
EXIT_HEALTHY_UNVERIFIED = 27

PARAMETER_NAMES = (
    "protocol_version",
    "transport",
    "publish_tf",
    "cmd_topic",
    "mcu_ip",
    "mcu_port",
    "local_port",
)


@dataclass
class ParameterCall:
    """Result of one GetParameters request."""

    status: str
    values: Dict[str, Any]
    duration: float
    error: str = ""


@dataclass
class StartupConfig:
    """Timeouts and expected values for the startup state machine."""

    expected_parameters: Dict[str, Any]
    origin: float
    node_timeout: float = 10.0
    parameter_timeout: float = 15.0
    parameter_call_timeout: float = 2.0
    data_timeout: float = 15.0
    poll_period: float = 0.1


def _node_fqn(name: str, namespace: str) -> str:
    namespace = namespace.rstrip("/")
    if not namespace:
        return f"/{name}"
    return f"{namespace}/{name}"


def _integer(value: Any, default: int = -1) -> int:
    try:
        return int(str(value), 0)
    except (TypeError, ValueError):
        return default


def _parameter_value(message: Any) -> Any:
    if message.type == ParameterType.PARAMETER_BOOL:
        return bool(message.bool_value)
    if message.type == ParameterType.PARAMETER_INTEGER:
        return int(message.integer_value)
    if message.type == ParameterType.PARAMETER_DOUBLE:
        return float(message.double_value)
    if message.type == ParameterType.PARAMETER_STRING:
        return str(message.string_value)
    return None


class RclpyStartupBackend(Node):
    """Expose process, graph, parameter and data observations."""

    def __init__(
        self,
        pid: int,
        start_ticks: int,
        origin: float,
        log_file: pathlib.Path,
    ) -> None:
        super().__init__(f"protocol42_startup_check_{os.getpid()}")
        self.pid = pid
        self.start_ticks = start_ticks
        self.origin = origin
        self.log_file = log_file
        self.first_base_elapsed: Optional[float] = None
        self.first_odom_elapsed: Optional[float] = None
        self.first_valid_elapsed: Optional[float] = None
        self.latest_status_flags: Optional[int] = None
        self.latest_safety_state: Optional[int] = None
        self.latest_diagnostic: Dict[str, str] = {}
        self.create_subscription(
            BaseState,
            "/base/state",
            self._base_callback,
            50,
        )
        self.create_subscription(
            Odometry,
            "/wheel/odom",
            self._odom_callback,
            50,
        )
        self.create_subscription(
            DiagnosticArray,
            "/diagnostics",
            self._diagnostic_callback,
            20,
        )
        self.parameter_client = self.create_client(
            GetParameters,
            "/base_driver_node/get_parameters",
        )

    def clock(self) -> float:
        return time.monotonic()

    def elapsed(self) -> float:
        return max(0.0, self.clock() - self.origin)

    def _base_callback(self, message: BaseState) -> None:
        if self.first_base_elapsed is None:
            self.first_base_elapsed = self.elapsed()
        self.latest_status_flags = int(message.status_flags)
        self.latest_safety_state = int(message.safety_state)

    def _odom_callback(self, _message: Odometry) -> None:
        if self.first_odom_elapsed is None:
            self.first_odom_elapsed = self.elapsed()

    def _diagnostic_callback(self, message: DiagnosticArray) -> None:
        # Protocol 5 publishes multiple washbot_base_driver/protocol* statuses
        # in one DiagnosticArray. Merge keys so later entries (e.g.
        # protocol5/communication) do not wipe odometry_state / session_ready.
        for status in message.status:
            if not status.name.startswith("washbot_base_driver/protocol"):
                continue
            for item in status.values:
                self.latest_diagnostic[item.key] = item.value

    def process_alive(self) -> bool:
        try:
            stat = pathlib.Path(f"/proc/{self.pid}/stat").read_text(
                encoding="utf-8"
            )
            fields = stat.rsplit(")", 1)[1].split()
            state = fields[0]
            current_ticks = int(fields[19])
        except (FileNotFoundError, IndexError, OSError, ValueError):
            return False
        return state != "Z" and current_ticks == self.start_ticks

    def node_discovered(self) -> bool:
        try:
            nodes = {
                _node_fqn(name, namespace)
                for name, namespace in self.get_node_names_and_namespaces()
            }
        except Exception:
            return False
        return "/base_driver_node" in nodes

    def parameter_service_ready(self) -> bool:
        return self.parameter_client.service_is_ready()

    def spin(self, duration: float) -> None:
        rclpy.spin_once(self, timeout_sec=max(0.0, duration))

    def call_parameters(
        self,
        names: Tuple[str, ...],
        timeout: float,
    ) -> ParameterCall:
        request = GetParameters.Request()
        request.names = list(names)
        started = self.clock()
        try:
            future = self.parameter_client.call_async(request)
        except Exception as error:
            return ParameterCall(
                "error",
                {},
                self.clock() - started,
                f"{type(error).__name__}: {error}",
            )
        deadline = started + timeout
        while self.clock() < deadline:
            if not self.process_alive():
                future.cancel()
                return ParameterCall(
                    "process_exited",
                    {},
                    self.clock() - started,
                )
            self.spin(min(0.1, max(0.0, deadline - self.clock())))
            if not future.done():
                continue
            try:
                response = future.result()
            except Exception as error:
                return ParameterCall(
                    "error",
                    {},
                    self.clock() - started,
                    f"{type(error).__name__}: {error}",
                )
            if response is None or len(response.values) != len(names):
                return ParameterCall(
                    "error",
                    {},
                    self.clock() - started,
                    "GetParameters返回值数量不匹配",
                )
            values = {
                name: _parameter_value(value)
                for name, value in zip(names, response.values)
            }
            return ParameterCall(
                "success",
                values,
                self.clock() - started,
            )
        future.cancel()
        return ParameterCall("timeout", {}, self.clock() - started)

    def health(self) -> Dict[str, Any]:
        diagnostic = self.latest_diagnostic
        status_flags = self.latest_status_flags
        base_fault_free = (
            status_flags is not None
            and not status_flags & (ODOM_INVALID | BASIC_FAULT_MASK)
            and self.latest_safety_state == 0
        )
        diagnostic_ready = (
            diagnostic.get("session_ready") == "true"
            and diagnostic.get("odometry_state") == "VALID"
            and diagnostic.get("wheel_odom_valid") == "true"
            and diagnostic.get("fault_latched") != "true"
            and _integer(diagnostic.get("safety_state")) == 0
            and not _integer(diagnostic.get("status_flags"), 0)
            & BASIC_FAULT_MASK
        )
        ready = (
            self.first_base_elapsed is not None
            and self.first_odom_elapsed is not None
            and base_fault_free
            and diagnostic_ready
        )
        if ready and self.first_valid_elapsed is None:
            self.first_valid_elapsed = self.elapsed()
        return {
            "base_state_received": self.first_base_elapsed is not None,
            "wheel_odom_received": self.first_odom_elapsed is not None,
            "status_flags": status_flags,
            "safety_state": self.latest_safety_state,
            "session_ready": diagnostic.get("session_ready", ""),
            "odometry_state": diagnostic.get("odometry_state", ""),
            "wheel_odom_valid": diagnostic.get("wheel_odom_valid", ""),
            "fault_latched": diagnostic.get("fault_latched", ""),
            "ready": ready,
            "first_base_state_s": self.first_base_elapsed,
            "first_wheel_odom_s": self.first_odom_elapsed,
            "odom_valid_s": self.first_valid_elapsed,
        }

    def log_tail(self, lines: int = 50) -> List[str]:
        try:
            content = self.log_file.read_text(
                encoding="utf-8",
                errors="replace",
            )
        except OSError as error:
            return [f"无法读取日志：{error}"]
        return content.splitlines()[-lines:]


def _timing(backend: Any, origin: float) -> float:
    return round(max(0.0, backend.clock() - origin), 3)


def run_startup_state_machine(
    backend: Any,
    config: StartupConfig,
    emit: Callable[[str], None] = print,
) -> Dict[str, Any]:
    """Run bounded startup phases against a real or test backend."""

    states: List[Dict[str, Any]] = []
    timings: Dict[str, Optional[float]] = {
        "process_started_s": None,
        "node_discovered_s": None,
        "parameter_services_discovered_s": None,
        "parameter_call_s": None,
        "parameters_verified_s": None,
        "base_state_first_frame_s": None,
        "wheel_odom_first_frame_s": None,
        "odom_valid_s": None,
        "total_s": None,
    }
    actual_parameters: Dict[str, Any] = {}

    def stage(name: str, timing_name: str) -> None:
        elapsed = _timing(backend, config.origin)
        states.append({"state": name, "elapsed_s": elapsed})
        timings[timing_name] = elapsed
        emit(f"[启动状态] {name} +{elapsed:.3f}s")

    def finish(
        code: int,
        reason: str,
        health: Optional[Dict[str, Any]] = None,
        log_tail: Optional[List[str]] = None,
    ) -> Dict[str, Any]:
        snapshot = health if health is not None else backend.health()
        timings["base_state_first_frame_s"] = snapshot.get(
            "first_base_state_s"
        )
        timings["wheel_odom_first_frame_s"] = snapshot.get(
            "first_wheel_odom_s"
        )
        timings["odom_valid_s"] = snapshot.get("odom_valid_s")
        timings["total_s"] = _timing(backend, config.origin)
        result = "PASS" if code == 0 else "FAIL"
        if code == EXIT_HEALTHY_UNVERIFIED:
            result = "HEALTHY_UNVERIFIED"
        return {
            "result": result,
            "exit_code": code,
            "reason": reason,
            "states": states,
            "timings": timings,
            "expected_parameters": config.expected_parameters,
            "actual_parameters": actual_parameters,
            "health": snapshot,
            "log_tail": log_tail or [],
        }

    def process_failure() -> Dict[str, Any]:
        lines = backend.log_tail(50)
        emit("[拒绝] base_driver进程提前退出。日志最后50行：")
        for line in lines:
            emit(line)
        return finish(
            EXIT_PROCESS,
            "base_driver进程提前退出",
            log_tail=lines,
        )

    if not backend.process_alive():
        return process_failure()
    stage("PROCESS_STARTED", "process_started_s")

    node_deadline = backend.clock() + config.node_timeout
    while not backend.node_discovered():
        if not backend.process_alive():
            return process_failure()
        if backend.clock() >= node_deadline:
            health = backend.health()
            reason = "未发现/base_driver_node"
            if health.get("ready"):
                emit(
                    "[拒绝] 运行健康但节点发现未完成；"
                    "正式继续前仍需完成参数核验。"
                )
                return finish(EXIT_HEALTHY_UNVERIFIED, reason, health)
            emit(f"[拒绝] {reason}")
            return finish(EXIT_NODE, reason, health)
        backend.spin(
            min(config.poll_period, node_deadline - backend.clock())
        )
    stage("NODE_DISCOVERED", "node_discovered_s")

    parameter_deadline = backend.clock() + config.parameter_timeout
    service_discovered = False
    call_attempted = False
    last_call_error = ""
    while backend.clock() < parameter_deadline:
        if not backend.process_alive():
            return process_failure()
        if not backend.parameter_service_ready():
            backend.spin(
                min(
                    config.poll_period,
                    parameter_deadline - backend.clock(),
                )
            )
            continue
        if not service_discovered:
            service_discovered = True
            stage(
                "PARAMETER_SERVICES_DISCOVERED",
                "parameter_services_discovered_s",
            )
        call_attempted = True
        remaining = max(0.0, parameter_deadline - backend.clock())
        reply = backend.call_parameters(
            PARAMETER_NAMES,
            min(config.parameter_call_timeout, remaining),
        )
        if reply.status == "process_exited":
            return process_failure()
        if reply.status != "success":
            last_call_error = reply.error
            backend.spin(
                min(
                    config.poll_period,
                    max(0.0, parameter_deadline - backend.clock()),
                )
            )
            continue
        timings["parameter_call_s"] = round(reply.duration, 3)
        actual_parameters.update(reply.values)
        mismatches = {
            name: {
                "expected": expected,
                "actual": reply.values.get(name),
            }
            for name, expected in config.expected_parameters.items()
            if reply.values.get(name) != expected
        }
        if mismatches:
            reason = (
                "base_driver实际参数与启动计划不一致："
                + json.dumps(mismatches, ensure_ascii=False, sort_keys=True)
            )
            emit(f"[拒绝] {reason}")
            return finish(EXIT_PARAMETERS, reason)
        stage("PARAMETERS_VERIFIED", "parameters_verified_s")
        break
    else:
        health = backend.health()
        if not service_discovered:
            reason = "已发现节点，但参数服务未出现"
            code = EXIT_PARAMETER_SERVICE
        else:
            reason = "参数服务调用超时"
            if last_call_error:
                reason += f"：{last_call_error}"
            code = EXIT_PARAMETER_CALL
        if health.get("ready"):
            emit(
                f"[拒绝] {reason}；运行健康但参数核验未完成，"
                "正式继续前仍需完成核验。"
            )
            return finish(EXIT_HEALTHY_UNVERIFIED, reason, health)
        emit(f"[拒绝] {reason}")
        return finish(code, reason, health)

    data_deadline = backend.clock() + config.data_timeout
    base_announced = False
    while backend.clock() < data_deadline:
        if not backend.process_alive():
            return process_failure()
        health = backend.health()
        if health.get("base_state_received") and not base_announced:
            base_announced = True
            stage("BASE_STATE_RECEIVED", "base_state_first_frame_s")
        if health.get("ready"):
            stage("ODOM_VALID", "odom_valid_s")
            return finish(0, "Protocol 4.2 base_driver启动核验通过", health)
        backend.spin(
            min(config.poll_period, data_deadline - backend.clock())
        )

    health = backend.health()
    if not health.get("base_state_received"):
        reason = "参数已验证，但未收到BASE_STATE"
        code = EXIT_BASE_STATE
    else:
        reason = "BASE_STATE存在，但里程计未进入VALID"
        code = EXIT_ODOM_VALID
    emit(f"[拒绝] {reason}")
    return finish(code, reason, health)


def _write_report(path: pathlib.Path, report: Dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True)
        + "\n",
        encoding="utf-8",
    )


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--pid", type=int, required=True)
    parser.add_argument("--start-ticks", type=int, required=True)
    parser.add_argument("--log-file", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--origin", type=float, default=time.monotonic())
    parser.add_argument("--node-timeout", type=float, default=10.0)
    parser.add_argument("--parameter-timeout", type=float, default=15.0)
    parser.add_argument("--parameter-call-timeout", type=float, default=2.0)
    parser.add_argument("--data-timeout", type=float, default=15.0)
    parser.add_argument("--protocol-version", default="4.2")
    parser.add_argument("--transport", default="udp")
    parser.add_argument("--publish-tf", default="false")
    parser.add_argument("--cmd-topic", default="/cmd_vel_real_test")
    parser.add_argument("--mcu-ip", required=True)
    parser.add_argument("--mcu-port", type=int, required=True)
    parser.add_argument("--local-port", type=int, required=True)
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    expected = {
        "protocol_version": args.protocol_version,
        "transport": args.transport,
        "publish_tf": args.publish_tf.lower() == "true",
        "cmd_topic": args.cmd_topic,
        "mcu_ip": args.mcu_ip,
        "mcu_port": args.mcu_port,
        "local_port": args.local_port,
    }
    rclpy.init(args=None)
    backend = RclpyStartupBackend(
        args.pid,
        args.start_ticks,
        args.origin,
        args.log_file,
    )
    try:
        report = run_startup_state_machine(
            backend,
            StartupConfig(
                expected_parameters=expected,
                origin=args.origin,
                node_timeout=args.node_timeout,
                parameter_timeout=args.parameter_timeout,
                parameter_call_timeout=args.parameter_call_timeout,
                data_timeout=args.data_timeout,
            ),
        )
    finally:
        backend.destroy_node()
        rclpy.shutdown()
    _write_report(args.output, report)
    print("[启动耗时] " + json.dumps(
        report["timings"],
        ensure_ascii=False,
        sort_keys=True,
    ))
    print(f"[启动记录] {args.output}")
    return int(report["exit_code"])


if __name__ == "__main__":
    sys.exit(main())
