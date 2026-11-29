#!/usr/bin/env python3
"""Automated Protocol 4.3-B probe for loopback fake-MCU tests only."""

from __future__ import annotations

import argparse
import importlib.util
import pathlib
import sys
import time
import traceback
from importlib.machinery import SourceFileLoader
from typing import Callable, Dict, Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from washbot_msgs.msg import BaseState, UltrasonicState


def load_keyboard_module():
    candidates = (
        pathlib.Path(__file__).with_name("protocol41_keyboard_teleop"),
        pathlib.Path(__file__).with_name("protocol41_keyboard_teleop.py"),
    )
    path = next((candidate for candidate in candidates if candidate.is_file()), None)
    if path is None:
        raise RuntimeError("protocol41_keyboard_teleop executable not found")
    loader = SourceFileLoader("protocol41_keyboard_teleop", str(path))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    if spec is None:
        raise RuntimeError(f"cannot load keyboard module: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    loader.exec_module(module)
    return module


KEYBOARD = load_keyboard_module()


class Probe(Node):
    def __init__(self, topic: str) -> None:
        super().__init__("protocol43b_fake_probe")
        self.keyboard = KEYBOARD.Protocol41KeyboardTeleop(
            topic,
            0.05,
            0.10,
            fixed_speed=True,
            require_protocol43=True,
        )
        self._test_executor = SingleThreadedExecutor()
        self._test_executor.add_node(self)
        self._test_executor.add_node(self.keyboard)
        self.raw_publisher = self.create_publisher(Twist, topic, 10)
        self.base: Optional[BaseState] = None
        self.ultrasonic: Optional[UltrasonicState] = None
        self.diagnostics: Dict[str, str] = {}
        self.odom_count = 0
        self.stop_samples = 0
        self.nonzero_after_stop_clear = 0
        self.monitor_uncommanded_motion = False
        self.keyboard_suspended = False
        self.active_masks_seen = set()
        self.ultrasonic_samples = []
        self.create_subscription(BaseState, "/base/state", self.on_base, 50)
        self.create_subscription(
            UltrasonicState,
            "/base/ultrasonic_state",
            self.on_ultrasonic,
            50,
        )
        self.create_subscription(Odometry, "/wheel/odom", self.on_odom, 50)
        self.create_subscription(
            DiagnosticArray, "/diagnostics", self.on_diagnostics, 20
        )

    def on_base(self, message: BaseState) -> None:
        self.base = message
        if self.monitor_uncommanded_motion and not actual_stopped(self):
            self.nonzero_after_stop_clear += 1

    def on_ultrasonic(self, message: UltrasonicState) -> None:
        self.ultrasonic = message
        self.active_masks_seen.add(int(message.active_mask))
        self.ultrasonic_samples.append(
            (
                tuple(int(value) for value in message.distance_mm),
                int(message.valid_mask),
                int(message.active_mask),
                int(message.stop_mask),
            )
        )
        if int(message.stop_mask):
            self.stop_samples += 1

    def on_odom(self, _message: Odometry) -> None:
        self.odom_count += 1

    def on_diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if str(status.name).startswith("washbot_base_driver/protocol4"):
                self.diagnostics = {
                    str(item.key): str(item.value) for item in status.values
                }

    def spin_for(self, duration: float) -> None:
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            self._test_executor.spin_once(timeout_sec=0.02)

    def wait_for(self, predicate: Callable[[], bool], timeout: float, label: str) -> None:
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            self._test_executor.spin_once(timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError(f"timeout waiting for {label}")

    @staticmethod
    def key_for_command(vx: float, wz: float) -> str:
        commands: Dict[Tuple[float, float], str] = {
            (0.05, 0.0): "w",
            (-0.05, 0.0): "s",
            (0.0, 0.10): "a",
            (0.0, -0.10): "d",
            (0.0, 0.0): " ",
        }
        try:
            return commands[(vx, wz)]
        except KeyError as error:
            raise AssertionError(f"no supervised key for command {(vx, wz)}") from error

    def press_command(self, vx: float, wz: float) -> None:
        self.keyboard._handle_key(self.key_for_command(vx, wz))

    def press_mixed(self) -> None:
        self.keyboard._handle_key("e")

    def publish_for(self, vx: float, wz: float, duration: float) -> None:
        self.press_command(vx, wz)
        self.spin_for(duration)

    def publish_until(
        self,
        vx: float,
        wz: float,
        predicate: Callable[[], bool],
        timeout: float,
        label: str,
    ) -> None:
        self.press_command(vx, wz)
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            self._test_executor.spin_once(timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError(f"timeout waiting for {label}")

    def suspend_keyboard_publisher(self) -> None:
        if not self.keyboard_suspended:
            self.keyboard._publish_timer.cancel()
            self.keyboard_suspended = True

    def resume_keyboard_publisher(self) -> None:
        if self.keyboard_suspended:
            self.keyboard._publish_timer.reset()
            self.keyboard_suspended = False

    def publish_raw_once(self, vx: float, wz: float) -> None:
        message = Twist()
        message.linear.x = vx
        message.angular.z = wz
        self.raw_publisher.publish(message)

    def publish_raw_for(self, vx: float, wz: float, duration: float) -> None:
        deadline = time.monotonic() + duration
        next_publish = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_publish:
                self.publish_raw_once(vx, wz)
                next_publish = now + 0.05
            self._test_executor.spin_once(timeout_sec=0.02)

    def publish_raw_until(
        self,
        vx: float,
        wz: float,
        predicate: Callable[[], bool],
        timeout: float,
        label: str,
    ) -> None:
        deadline = time.monotonic() + timeout
        next_publish = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_publish:
                self.publish_raw_once(vx, wz)
                next_publish = now + 0.05
            self._test_executor.spin_once(timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError(f"timeout waiting for {label}")

    def stop(self) -> None:
        self.resume_keyboard_publisher()
        self.publish_for(0.0, 0.0, 0.7)

    def close(self) -> None:
        self._test_executor.remove_node(self.keyboard)
        self._test_executor.remove_node(self)
        self.keyboard.destroy_node()
        self._test_executor.shutdown()

    def ready(self, version: str = "4.3") -> bool:
        expected_ultrasonic = version == "4.3"
        return (
            self.base is not None
            and self.diagnostics.get("protocol_version") == version
            and self.diagnostics.get("session_ready") == "true"
            and self.diagnostics.get("odometry_state") == "VALID"
            and self.keyboard._diagnostic_protocol_version == version
            and self.keyboard._session_ready
            and (
                not expected_ultrasonic
                or (
                    self.diagnostics.get("ultrasonic_ready") == "true"
                    and self.keyboard._diagnostic_ultrasonic_ready
                )
            )
        )


def actual_stopped(node: Probe) -> bool:
    if node.base is None:
        return False
    return all(
        int(getattr(node.base, field)) == 0
        for field in (
            "vx_applied_mm_s",
            "wz_applied_mrad_s",
            "vx_actual_mm_s",
            "wz_actual_mrad_s",
            "left_velocity_mm_s",
            "right_velocity_mm_s",
        )
    )


def diagnostic_integer(node: Probe, key: str) -> Optional[int]:
    value = node.diagnostics.get(key)
    if value is None:
        return None
    try:
        return int(value, 0)
    except ValueError:
        return None


def protective_metadata_visible(
    node: Probe, expected_error: str, expected_safety_state: int
) -> bool:
    state = node.ultrasonic
    if state is None:
        return False
    expected_distances = (80, 1500, 1500, 1500)
    return (
        tuple(int(value) for value in state.distance_mm) == expected_distances
        and int(state.valid_mask) == 0x0F
        and int(state.warning_mask) == 0x00
        and int(state.stop_mask) == 0x01
        and int(state.hard_stop_mask) == 0x00
        and int(state.fault_mask) == 0x00
        and int(state.safety_state) == expected_safety_state
        and int(state.forward_limit_mm_s) == 1000
        and int(state.reverse_limit_mm_s) == 1000
        and int(state.rotation_limit_mrad_s) == 600
        and diagnostic_integer(node, "ultrasonic_valid_mask") == 0x0F
        and diagnostic_integer(node, "ultrasonic_warning_mask") == 0x00
        and diagnostic_integer(node, "ultrasonic_stop_mask") == 0x01
        and diagnostic_integer(node, "ultrasonic_hard_stop_mask") == 0x00
        and diagnostic_integer(node, "ultrasonic_fault_mask") == 0x00
        and diagnostic_integer(node, "ultrasonic_safety_state")
        == expected_safety_state
        and diagnostic_integer(node, "ultrasonic_forward_limit_mm_s") == 1000
        and diagnostic_integer(node, "ultrasonic_reverse_limit_mm_s") == 1000
        and diagnostic_integer(node, "ultrasonic_rotation_limit_mrad_s") == 600
        and diagnostic_integer(node, "us0_distance_mm") == 80
        and diagnostic_integer(node, "host_ultrasonic_stop_lock_mask") == 0x01
        and diagnostic_integer(node, "ultrasonic_healthy_frames") == 0
        and node.diagnostics.get("ultrasonic_last_error") == expected_error
    )


def assert_directional_stop(
    node: Probe,
    vx: float,
    wz: float,
    expected_active: int,
    expected_stop: int,
) -> None:
    node.active_masks_seen.clear()
    node.ultrasonic_samples.clear()
    node.publish_for(vx, wz, 1.0)
    node.wait_for(
        lambda: node.ultrasonic is not None
        and int(node.ultrasonic.stop_mask) & expected_stop != 0,
        2.0,
        "directional stop_mask",
    )
    assert node.ultrasonic is not None
    assert expected_active in node.active_masks_seen, (
        f"active_masks_seen={sorted(node.active_masks_seen)}, "
        f"missing=0x{expected_active:02X}"
    )
    assert int(node.ultrasonic.active_mask) in (0, expected_active), (
        f"latest active_mask=0x{int(node.ultrasonic.active_mask):02X}, "
        f"expected 0x00 or 0x{expected_active:02X}"
    )
    close_samples = [
        sample
        for sample in node.ultrasonic_samples
        if sample[2] == expected_active
        and any(
            expected_stop & (1 << index) and distance <= 300
            for index, distance in enumerate(sample[0])
        )
    ]
    assert len(close_samples) >= 2, f"close_samples={close_samples}"
    assert close_samples[0][3] & expected_stop == 0, close_samples[:2]
    assert close_samples[1][3] & expected_stop != 0, close_samples[:2]
    node.wait_for(lambda: actual_stopped(node), 1.0, "actual velocity zero")


def run_case(node: Probe, case: str) -> None:
    if case == "profile42":
        node.wait_for(lambda: node.ready("4.2"), 8.0, "Protocol 4.2 ready")
        node.wait_for(lambda: node.odom_count >= 10, 3.0, "Protocol 4.2 odometry")
        node.wait_for(
            lambda: node.ultrasonic is not None
            and int(node.ultrasonic.stop_mask) == 0x10
            and node.diagnostics.get("ultrasonic_stop_mask") == "0x10"
            and node.diagnostics.get("host_ultrasonic_stop_lock_mask") == "0x0",
            4.0,
            "Protocol 4.2 raw stop mask remains separate from host lock",
        )
        node.suspend_keyboard_publisher()
        node.publish_raw_until(
            -0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) < 0,
            1.5,
            "Protocol 4.2 motion ignores Protocol 4.3 mask",
        )
        node.publish_raw_for(0.0, 0.0, 0.4)
        node.resume_keyboard_publisher()
        return

    if case == "startup_fault":
        node.wait_for(
            lambda: node.base is not None
            and node.ultrasonic is not None
            and int(node.ultrasonic.fault_mask) == 0x01
            and node.diagnostics.get("protocol_version") == "4.3"
            and node.diagnostics.get("session_ready") == "true"
            and node.diagnostics.get("ultrasonic_ready") == "false"
            and node.keyboard._diagnostic_protocol_version == "4.3"
            and node.keyboard._session_ready,
            8.0,
            "Protocol 4.3 limited maintenance session",
        )
        node.publish_for(0.05, 0.0, 0.8)
        assert actual_stopped(node), "front fault allowed unsafe forward motion"
        node.publish_until(
            -0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) < 0,
            1.5,
            "startup front fault maintenance reverse",
        )
        return

    if case == "inactive_fault":
        node.wait_for(
            lambda: node.base is not None
            and node.ultrasonic is not None
            and int(node.ultrasonic.fault_mask) == 0x04
            and node.diagnostics.get("protocol_version") == "4.3"
            and node.diagnostics.get("session_ready") == "true"
            and node.keyboard._diagnostic_protocol_version == "4.3"
            and node.keyboard._session_ready,
            8.0,
            "limited session with rear-channel fault",
        )
        node.publish_until(
            0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) > 0,
            1.5,
            "forward with non-active rear fault",
        )
        node.publish_for(-0.05, 0.0, 0.5)
        assert node.keyboard.control.motion == "stop"
        assert actual_stopped(node), "rear fault allowed unsafe reverse motion"
        return

    if case == "autonomous_fault":
        node.wait_for(lambda: node.ready(), 8.0, "Protocol 4.3 autonomous ready")
        node.suspend_keyboard_publisher()
        node.publish_raw_until(
            0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) > 0,
            1.5,
            "autonomous motion before ultrasonic stop",
        )
        node.wait_for(
            lambda: node.ultrasonic is not None
            and int(node.ultrasonic.stop_mask) != 0
            and node.diagnostics.get("session_ready") == "false"
            and node.diagnostics.get("motion_allowed") == "false",
            3.0,
            "autonomous fail-closed ultrasonic stop",
        )
        node.wait_for(lambda: actual_stopped(node), 1.5, "autonomous stop velocity zero")
        node.publish_raw_for(-0.05, 0.0, 0.6)
        node.publish_raw_for(0.0, 0.10, 0.6)
        assert node.diagnostics.get("session_ready") == "false"
        assert node.diagnostics.get("motion_allowed") == "false"
        assert actual_stopped(node), "autonomous mode allowed motion after ultrasonic stop"
        node.resume_keyboard_publisher()
        return

    if case in ("stop_metadata_mismatch", "stop_limit_mismatch"):
        expected_error = (
            "stop_mask_safety_state_mismatch"
            if case == "stop_metadata_mismatch"
            else "stop_limits_not_zero"
        )
        expected_safety_state = 0 if case == "stop_metadata_mismatch" else 2
        node.wait_for(lambda: node.ready(), 8.0, "Protocol 4.3 ready")
        invalid_payloads_before = diagnostic_integer(node, "invalid_payloads") or 0
        node.suspend_keyboard_publisher()
        node.publish_raw_until(
            -0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) < 0,
            1.5,
            "reverse motion before metadata mismatch",
        )
        node.wait_for(
            lambda: protective_metadata_visible(
                node, expected_error, expected_safety_state
            )
            and (diagnostic_integer(node, "invalid_payloads") or 0)
            > invalid_payloads_before
            and node.diagnostics.get("ultrasonic_ready") == "false"
            and node.diagnostics.get("motion_allowed") == "false",
            12.0,
            "host lock from lower-controller stop metadata mismatch",
        )
        node.wait_for(
            lambda: actual_stopped(node),
            1.5,
            "host interlock consumed active reverse command",
        )
        first_invalid_payloads = diagnostic_integer(node, "invalid_payloads") or 0
        node.wait_for(
            lambda: (diagnostic_integer(node, "invalid_payloads") or 0)
            > first_invalid_payloads
            and node.diagnostics.get("ultrasonic_ready") == "false",
            2.5,
            "continuous metadata mismatch remains unhealthy",
        )
        assert protective_metadata_visible(
            node, expected_error, expected_safety_state
        )
        assert actual_stopped(node), "old reverse command resumed after host lock"
        node.publish_raw_for(-0.05, 0.0, 0.5)
        assert actual_stopped(node), "metadata mismatch allowed blocked reverse"
        node.publish_raw_until(
            0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) > 0,
            1.5,
            "new forward maintenance escape command",
        )
        node.publish_raw_for(0.0, 0.0, 0.3)
        node.resume_keyboard_publisher()
        return

    if case == "autonomous_metadata_mismatch":
        node.wait_for(lambda: node.ready(), 8.0, "Protocol 4.3 autonomous ready")
        invalid_payloads_before = diagnostic_integer(node, "invalid_payloads") or 0
        node.suspend_keyboard_publisher()
        node.publish_raw_until(
            -0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) < 0,
            1.5,
            "autonomous reverse before metadata mismatch",
        )
        node.wait_for(
            lambda: protective_metadata_visible(
                node, "stop_mask_safety_state_mismatch", 0
            )
            and (diagnostic_integer(node, "invalid_payloads") or 0)
            > invalid_payloads_before
            and node.diagnostics.get("session_ready") == "false"
            and node.diagnostics.get("ultrasonic_ready") == "false"
            and node.diagnostics.get("ultrasonic_healthy_frames") == "0"
            and node.diagnostics.get("motion_allowed") == "false",
            8.0,
            "autonomous metadata mismatch fail-closed",
        )
        node.wait_for(
            lambda: actual_stopped(node), 1.5, "autonomous metadata stop"
        )
        first_invalid_payloads = diagnostic_integer(node, "invalid_payloads") or 0
        node.wait_for(
            lambda: (diagnostic_integer(node, "invalid_payloads") or 0)
            > first_invalid_payloads,
            2.5,
            "continuous autonomous metadata mismatch",
        )
        node.nonzero_after_stop_clear = 0
        node.monitor_uncommanded_motion = True
        node.publish_raw_for(0.05, 0.0, 0.5)
        node.publish_raw_for(-0.05, 0.0, 0.5)
        node.publish_raw_for(0.0, 0.10, 0.5)
        node.monitor_uncommanded_motion = False
        assert node.nonzero_after_stop_clear == 0
        assert actual_stopped(node), "autonomous metadata mismatch allowed motion"
        node.resume_keyboard_publisher()
        return

    if case == "invalid_semantics":
        node.wait_for(lambda: node.ready(), 8.0, "Protocol 4.3 ready")
        invalid_payloads_before = diagnostic_integer(node, "invalid_payloads") or 0
        node.suspend_keyboard_publisher()
        node.publish_raw_until(
            -0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) < 0,
            1.5,
            "reverse motion before non-protective semantic error",
        )
        node.wait_for(
            lambda: node.diagnostics.get("ultrasonic_last_error")
            == "distance_validity_mismatch"
            and (diagnostic_integer(node, "invalid_payloads") or 0)
            > invalid_payloads_before
            and node.diagnostics.get("host_ultrasonic_stop_lock_mask") == "0x0"
            and node.diagnostics.get("host_ultrasonic_fault_lock_mask") == "0x0"
            and node.diagnostics.get("session_ready") == "false"
            and node.diagnostics.get("ultrasonic_ready") == "false"
            and node.diagnostics.get("ultrasonic_healthy_frames") == "0"
            and node.diagnostics.get("motion_allowed") == "false",
            8.0,
            "non-protective semantic error fail-closed",
        )
        node.wait_for(
            lambda: actual_stopped(node), 1.5, "semantic error velocity zero"
        )
        first_invalid_payloads = diagnostic_integer(node, "invalid_payloads") or 0
        node.wait_for(
            lambda: (diagnostic_integer(node, "invalid_payloads") or 0)
            > first_invalid_payloads
            and node.diagnostics.get("ultrasonic_healthy_frames") == "0",
            2.5,
            "continuous semantic errors remain unhealthy",
        )
        node.nonzero_after_stop_clear = 0
        node.monitor_uncommanded_motion = True
        node.publish_raw_for(-0.05, 0.0, 0.5)
        node.publish_raw_for(0.05, 0.0, 0.5)
        node.publish_raw_for(0.0, -0.10, 0.5)
        node.monitor_uncommanded_motion = False
        assert node.nonzero_after_stop_clear == 0
        assert actual_stopped(node), "non-protective semantic error allowed motion"
        node.resume_keyboard_publisher()
        return

    node.wait_for(lambda: node.ready(), 8.0, "Protocol 4.3 ready")
    if case == "normal":
        return
    if case == "front":
        assert_directional_stop(node, 0.05, 0.0, 0x03, 0x03)
        node.publish_until(
            -0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) < 0,
            1.5,
            "front obstacle maintenance reverse",
        )
        return
    if case == "rear":
        assert_directional_stop(node, -0.05, 0.0, 0x0C, 0x0C)
        node.publish_until(
            0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) > 0,
            1.5,
            "rear obstacle maintenance forward",
        )
        return
    if case in ("rotate_left", "rotate_right"):
        wz = 0.10 if case == "rotate_left" else -0.10
        assert_directional_stop(node, 0.0, wz, 0x0F, 0x0F)
        return
    if case == "mixed":
        node.ultrasonic_samples.clear()
        node.press_mixed()
        node.wait_for(
            lambda: node.ultrasonic is not None
            and int(node.ultrasonic.stop_mask) & 0x0C != 0,
            5.0,
            "mixed vx+wz rear stop",
        )
        assert any(sample[2] == 0x0F for sample in node.ultrasonic_samples)
        node.wait_for(lambda: actual_stopped(node), 1.0, "mixed command zero")
        return
    if case == "fault":
        node.suspend_keyboard_publisher()
        node.publish_raw_until(
            0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) > 0,
            1.5,
            "forward motion before new fault edge",
        )
        node.publish_raw_until(
            0.05,
            0.0,
            lambda: node.ultrasonic is not None
            and int(node.ultrasonic.fault_mask) == 0x01,
            8.0,
            "single US0 fault",
        )
        node.wait_for(
            lambda: actual_stopped(node)
            and node.diagnostics.get("host_ultrasonic_fault_lock_mask") == "0x1",
            2.0,
            "new fault edge host lock and stop",
        )
        node.spin_for(0.4)
        assert actual_stopped(node), "old forward command resumed after fault edge"
        node.publish_raw_until(
            -0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) < 0,
            1.5,
            "single front-channel fault maintenance reverse",
        )
        node.publish_raw_for(0.0, 0.0, 0.4)
        node.resume_keyboard_publisher()
        return
    if case == "timeout":
        node.wait_for(
            lambda: node.diagnostics.get("session_ready") == "false"
            and node.diagnostics.get("motion_allowed") == "false",
            8.0,
            "ULTRASONIC_STATE timeout gate",
        )
        assert node.diagnostics.get("ultrasonic_last_error") == "ULTRASONIC_STATE_timeout"
        assert actual_stopped(node)
        node.wait_for(
            lambda: node.diagnostics.get("odometry_state") == "LOST"
            and node.diagnostics.get("session_ready") == "false"
            and node.diagnostics.get("motion_allowed") == "false",
            5.0,
            "overall BASE_STATE communication loss gate",
        )
        assert actual_stopped(node)
        return
    if case == "recovery":
        node.ultrasonic_samples.clear()
        node.publish_for(0.05, 0.0, 1.4)
        node.wait_for(
            lambda: node.ultrasonic is not None
            and int(node.ultrasonic.stop_mask) != 0,
            2.0,
            "front stop before recovery",
        )
        node.stop()
        node.suspend_keyboard_publisher()
        node.spin_for(1.1)
        assert node.ultrasonic is not None
        assert int(node.ultrasonic.stop_mask) != 0
        blocked_commands_before = int(
            node.diagnostics.get("host_ultrasonic_blocked_commands", "0")
        )
        node.publish_raw_once(0.05, 0.0)
        node.wait_for(
            lambda: int(
                node.diagnostics.get("host_ultrasonic_blocked_commands", "0")
            )
            > blocked_commands_before
            and node.ultrasonic is not None
            and int(node.ultrasonic.stop_mask) != 0,
            2.0,
            "cmd_callback consumed command while front lock was active",
        )
        assert actual_stopped(node), "locked dangerous command reached the chassis"
        node.ultrasonic_samples.clear()
        node.nonzero_after_stop_clear = 0
        node.monitor_uncommanded_motion = True
        node.wait_for(
            lambda: node.ultrasonic is not None
            and int(node.ultrasonic.stop_mask) == 0,
            4.0,
            "five-frame hysteresis release",
        )
        node.spin_for(0.3)
        node.monitor_uncommanded_motion = False
        release_samples = [
            sample
            for sample in node.ultrasonic_samples
            if sample[1] & 0x03 == 0x03
            and all(
                sample[0][index] > 400
                for index in (0, 1)
            )
        ]
        assert len(release_samples) >= 5, release_samples
        assert all(sample[3] & 0x03 for sample in release_samples[:4])
        assert release_samples[4][3] & 0x03 == 0
        assert node.nonzero_after_stop_clear == 0, (
            "consumed dangerous command resumed after host lock release"
        )
        assert actual_stopped(node), "old command recovered without a new publisher command"
        node.publish_raw_until(
            0.05,
            0.0,
            lambda: node.base is not None and int(node.base.vx_actual_mm_s) > 0,
            1.5,
            "fresh command after recovery",
        )
        node.publish_raw_for(0.0, 0.0, 0.4)
        node.resume_keyboard_publisher()
        assert node.stop_samples >= 5
        return
    if case == "release_invalid":
        node.publish_for(0.05, 0.0, 1.4)
        node.wait_for(
            lambda: node.ultrasonic is not None
            and int(node.ultrasonic.stop_mask) & 0x01 != 0,
            3.0,
            "stop before invalid release",
        )
        node.stop()
        node.ultrasonic_samples.clear()
        node.wait_for(
            lambda: node.ultrasonic is not None
            and int(node.ultrasonic.stop_mask) & 0x01 == 0,
            5.0,
            "release after invalid reset plus five valid frames",
        )
        samples = [
            sample
            for sample in node.ultrasonic_samples
            if sample[0][0] > 400 or sample[0][0] == 0xFFFF
        ]
        invalid_index = next(
            index for index, sample in enumerate(samples) if not sample[1] & 0x01
        )
        after_invalid = samples[invalid_index + 1:]
        assert len(after_invalid) >= 5, samples
        assert all(sample[3] & 0x01 for sample in after_invalid[:4])
        assert after_invalid[4][3] & 0x01 == 0
        return
    if case == "threshold_jitter":
        node.ultrasonic_samples.clear()
        node.publish_for(0.05, 0.0, 5.0)
        close_samples = [
            sample
            for sample in node.ultrasonic_samples
            if sample[2] == 0x03 and sample[0][0] in (300, 301)
        ]
        assert [sample[0][0] for sample in close_samples[:4]] == [
            300, 301, 300, 300
        ], close_samples
        assert [sample[3] & 0x01 for sample in close_samples[:4]] == [0, 0, 0, 1]
        return
    raise AssertionError(f"unknown case: {case}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/cmd_vel_fake_protocol43b")
    parser.add_argument(
        "--case",
        required=True,
        choices=(
            "normal",
            "front",
            "rear",
            "rotate_left",
            "rotate_right",
            "mixed",
            "fault",
            "timeout",
            "recovery",
            "release_invalid",
            "threshold_jitter",
            "startup_fault",
            "inactive_fault",
            "autonomous_fault",
            "stop_metadata_mismatch",
            "stop_limit_mismatch",
            "autonomous_metadata_mismatch",
            "invalid_semantics",
            "profile42",
        ),
    )
    args = parser.parse_args()
    rclpy.init()
    node = Probe(args.topic)
    try:
        run_case(node, args.case)
        print(f"PASS protocol43b fake case={args.case}")
        return 0
    except BaseException as error:
        print(f"FAIL protocol43b fake case={args.case}: {error}", file=sys.stderr)
        traceback.print_exc()
        return 1
    finally:
        try:
            node.stop()
        finally:
            node.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
