#!/usr/bin/env python3
"""Tests for the bounded Protocol 4.2 startup state machine."""

import importlib.util
import math
import pathlib
import re
import sys
from typing import Any, Dict, List, Optional, Tuple


SCRIPT = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "protocol42_startup_check.py"
)
SPEC = importlib.util.spec_from_file_location(
    "protocol42_startup_check",
    SCRIPT,
)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


EXPECTED = {
    "protocol_version": "4.2",
    "transport": "udp",
    "publish_tf": False,
    "cmd_topic": "/cmd_vel_real_test",
    "mcu_ip": "192.168.10.5",
    "mcu_port": 20001,
    "local_port": 20001,
}


class FakeBackend:
    """Advance a deterministic clock while exposing scheduled events."""

    def __init__(
        self,
        *,
        exit_at: float = math.inf,
        node_at: float = 0.1,
        service_at: float = 0.2,
        base_at: float = 0.3,
        odom_at: float = 0.4,
        valid_at: float = 0.5,
        parameters: Optional[Dict[str, Any]] = None,
        calls: Optional[List[str]] = None,
        log_lines: Optional[List[str]] = None,
    ) -> None:
        self.now = 0.0
        self.exit_at = exit_at
        self.node_at = node_at
        self.service_at = service_at
        self.base_at = base_at
        self.odom_at = odom_at
        self.valid_at = valid_at
        self.parameters = parameters or dict(EXPECTED)
        self.calls = list(calls or ["success"])
        self.log_lines = log_lines or []

    def clock(self) -> float:
        return self.now

    def process_alive(self) -> bool:
        return self.now < self.exit_at

    def node_discovered(self) -> bool:
        return self.now >= self.node_at

    def parameter_service_ready(self) -> bool:
        return self.now >= self.service_at

    def spin(self, duration: float) -> None:
        self.now += max(0.001, duration)

    def call_parameters(
        self,
        _names: Tuple[str, ...],
        timeout: float,
    ) -> Any:
        outcome = self.calls.pop(0) if self.calls else "success"
        if outcome == "timeout":
            self.now += timeout
            return MODULE.ParameterCall("timeout", {}, timeout)
        if outcome == "error":
            self.now += 0.05
            return MODULE.ParameterCall(
                "error",
                {},
                0.05,
                "temporary service error",
            )
        if outcome == "process_exited":
            self.now = self.exit_at
            return MODULE.ParameterCall("process_exited", {}, 0.05)
        self.now += 0.05
        return MODULE.ParameterCall(
            "success",
            dict(self.parameters),
            0.05,
        )

    def health(self) -> Dict[str, Any]:
        base = self.now >= self.base_at
        odom = self.now >= self.odom_at
        ready = self.now >= self.valid_at and base and odom
        return {
            "base_state_received": base,
            "wheel_odom_received": odom,
            "status_flags": 0 if base else None,
            "safety_state": 0 if base else None,
            "session_ready": "true" if ready else "false",
            "odometry_state": "VALID" if ready else "WAITING",
            "wheel_odom_valid": "true" if ready else "false",
            "fault_latched": "false",
            "ready": ready,
            "first_base_state_s": self.base_at if base else None,
            "first_wheel_odom_s": self.odom_at if odom else None,
            "odom_valid_s": self.valid_at if ready else None,
        }

    def log_tail(self, lines: int = 50) -> List[str]:
        return self.log_lines[-lines:]


def run(backend: FakeBackend, **timeouts: float) -> Dict[str, Any]:
    config = MODULE.StartupConfig(
        expected_parameters=dict(EXPECTED),
        origin=0.0,
        node_timeout=timeouts.get("node_timeout", 1.0),
        parameter_timeout=timeouts.get("parameter_timeout", 1.0),
        parameter_call_timeout=timeouts.get(
            "parameter_call_timeout",
            0.2,
        ),
        data_timeout=timeouts.get("data_timeout", 1.0),
        poll_period=0.05,
    )
    return MODULE.run_startup_state_machine(
        backend,
        config,
        emit=lambda _line: None,
    )


def test_normal_fast_startup() -> None:
    report = run(FakeBackend())
    assert report["exit_code"] == 0
    assert [item["state"] for item in report["states"]] == [
        "PROCESS_STARTED",
        "NODE_DISCOVERED",
        "PARAMETER_SERVICES_DISCOVERED",
        "PARAMETERS_VERIFIED",
        "BASE_STATE_RECEIVED",
        "ODOM_VALID",
    ]


def test_delayed_node_discovery() -> None:
    report = run(FakeBackend(node_at=0.7, service_at=0.8))
    assert report["exit_code"] == 0
    assert report["timings"]["node_discovered_s"] >= 0.7


def test_delayed_parameter_service_discovery() -> None:
    report = run(FakeBackend(service_at=0.8))
    assert report["exit_code"] == 0
    assert report["timings"]["parameter_services_discovered_s"] >= 0.8


def test_first_parameter_call_times_out_then_succeeds() -> None:
    backend = FakeBackend(calls=["timeout", "success"])
    report = run(backend)
    assert report["exit_code"] == 0
    assert report["actual_parameters"] == EXPECTED


def test_invalid_parameters_then_process_exit_reports_log() -> None:
    backend = FakeBackend(
        exit_at=0.3,
        calls=["process_exited"],
        log_lines=["invalid parameter: transport"],
    )
    report = run(backend)
    assert report["exit_code"] == MODULE.EXIT_PROCESS
    assert report["log_tail"] == ["invalid parameter: transport"]


def test_udp_bind_failure_reports_process_exit() -> None:
    backend = FakeBackend(
        exit_at=0.15,
        node_at=math.inf,
        log_lines=["Unable to open udp transport: Address already in use"],
    )
    report = run(backend)
    assert report["exit_code"] == MODULE.EXIT_PROCESS
    assert "Address already in use" in report["log_tail"][0]


def test_live_process_without_node_is_distinct() -> None:
    report = run(
        FakeBackend(
            node_at=math.inf,
            base_at=math.inf,
            odom_at=math.inf,
            valid_at=math.inf,
        )
    )
    assert report["exit_code"] == MODULE.EXIT_NODE
    assert report["reason"] == "未发现/base_driver_node"


def test_node_without_parameter_service_is_distinct() -> None:
    report = run(
        FakeBackend(
            service_at=math.inf,
            base_at=math.inf,
            odom_at=math.inf,
            valid_at=math.inf,
        )
    )
    assert report["exit_code"] == MODULE.EXIT_PARAMETER_SERVICE
    assert report["reason"] == "已发现节点，但参数服务未出现"


def test_parameter_mismatch_is_distinct() -> None:
    parameters = dict(EXPECTED)
    parameters["cmd_topic"] = "/cmd_vel"
    report = run(FakeBackend(parameters=parameters))
    assert report["exit_code"] == MODULE.EXIT_PARAMETERS
    assert "实际参数与启动计划不一致" in report["reason"]


def test_parameters_valid_without_base_state_is_distinct() -> None:
    report = run(
        FakeBackend(
            base_at=math.inf,
            odom_at=math.inf,
            valid_at=math.inf,
        )
    )
    assert report["exit_code"] == MODULE.EXIT_BASE_STATE
    assert report["reason"] == "参数已验证，但未收到BASE_STATE"


def test_healthy_reused_driver_passes() -> None:
    backend = FakeBackend(
        node_at=0.0,
        service_at=0.0,
        base_at=0.0,
        odom_at=0.0,
        valid_at=0.0,
    )
    assert run(backend)["exit_code"] == 0


def test_full_cold_start_passes() -> None:
    report = run(
        FakeBackend(
            node_at=0.4,
            service_at=0.7,
            base_at=0.8,
            odom_at=0.9,
            valid_at=1.0,
        ),
        node_timeout=2.0,
        parameter_timeout=2.0,
        data_timeout=2.0,
    )
    assert report["exit_code"] == 0
    assert report["timings"]["odom_valid_s"] >= 1.0


def test_healthy_transport_is_preserved_when_verification_times_out() -> None:
    backend = FakeBackend(
        service_at=math.inf,
        base_at=0.2,
        odom_at=0.3,
        valid_at=0.4,
    )
    report = run(backend)
    assert report["exit_code"] == MODULE.EXIT_HEALTHY_UNVERIFIED
    assert report["result"] == "HEALTHY_UNVERIFIED"


def _function_body(script: str, name: str) -> str:
    marker = f"{name}() {{"
    start = script.index(marker)
    match = re.search(
        r"\n[a-zA-Z_][a-zA-Z0-9_]*\(\) (?:\{|\\\n)",
        script[start + len(marker):],
    )
    assert match is not None
    return script[start:start + len(marker) + match.start()]


def test_modes_12_13_and_141_share_startup_entry() -> None:
    debug_script = SCRIPT.parents[3] / "debug.sh"
    text = debug_script.read_text(encoding="utf-8")
    for function in (
        "debug_real_base_new",
        "debug_real_joint_new",
        "debug_mapping_new",
    ):
        assert (
            "start_and_verify_protocol42_base_driver"
            in _function_body(text, function)
        )
