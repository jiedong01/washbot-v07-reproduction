#!/usr/bin/env python3
"""Pure-Python policy tests for protocol41_bench_motion.py."""

from __future__ import annotations

import dataclasses
import importlib.util
import pathlib
import sys
import types
import unittest


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "protocol41_bench_motion.py"
)
SPEC = importlib.util.spec_from_file_location("protocol41_bench_motion", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
bench = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = bench
SPEC.loader.exec_module(bench)


def state(**overrides: int) -> object:
    values = dict(
        received_at=100.0,
        frame_seq=1,
        boot_id=1,
        session_id_echo=123,
        cmd_seq_echo=10,
        vx_command_mm_s=0,
        wz_command_mrad_s=0,
        vx_applied_mm_s=0,
        wz_applied_mrad_s=0,
        vx_actual_mm_s=0,
        wz_actual_mrad_s=0,
        left_velocity_mm_s=0,
        right_velocity_mm_s=0,
        control_mode=0,
        safety_state=0,
        status_flags=bench.STATUS_ODOM_INVALID | 1,
    )
    values.update(overrides)
    return bench.BaseStateSnapshot(**values)


def health(**overrides: object) -> object:
    values = dict(
        received_at=100.0,
        transport_connected=True,
        session_ready=True,
        parser_crc_errors=0,
        invalid_datagrams=0,
        unexpected_udp_sources=0,
        level=1,
        message="wheel odometry invalid",
    )
    values.update(overrides)
    return bench.DiagnosticHealth(**values)


class FixedActionContractTests(unittest.TestCase):
    def test_only_fixed_actions_and_values_are_exposed(self) -> None:
        self.assertEqual(
            set(bench.ACTIONS),
            {"stop", "forward", "reverse", "rotate_left", "rotate_right"},
        )
        self.assertEqual(bench.ACTIONS["forward"], bench.ActionSpec(0.03, 0.0))
        self.assertEqual(bench.ACTIONS["reverse"], bench.ActionSpec(-0.03, 0.0))
        self.assertEqual(
            bench.ACTIONS["rotate_left"], bench.ActionSpec(0.0, 0.08)
        )
        self.assertEqual(
            bench.ACTIONS["rotate_right"], bench.ActionSpec(0.0, -0.08)
        )
        self.assertEqual(bench.PUBLISH_HZ, 20.0)
        self.assertEqual(bench.ACTION_DURATION_S, 1.0)
        self.assertEqual(bench.ACTION_FRAME_COUNT, 20)

    def test_cli_has_no_speed_or_duration_arguments(self) -> None:
        parser = bench._argument_parser()
        parsed = parser.parse_args(["forward"])
        self.assertEqual(vars(parsed), {"action": "forward"})


class PreflightTests(unittest.TestCase):
    def test_three_stationary_frames_allow_odom_invalid(self) -> None:
        samples = [state(received_at=t, frame_seq=i) for i, t in enumerate((99.8, 99.85, 99.9))]
        self.assertEqual(bench.preflight_reasons(samples, health(), 100.0), [])

    def test_stationary_disabled_frames_are_allowed_only_during_preflight(self) -> None:
        disabled = state(
            safety_state=bench.SAFETY_DISABLED,
            status_flags=bench.STATUS_ODOM_INVALID,
        )
        samples = [
            dataclasses.replace(disabled, received_at=t, frame_seq=i)
            for i, t in enumerate((99.8, 99.85, 99.9))
        ]
        self.assertEqual(bench.preflight_reasons(samples, health(), 100.0), [])

        runtime = bench.runtime_link_reasons(disabled, health(), health(), 100.0)
        self.assertTrue(any("safety_state=6" in reason for reason in runtime))
        self.assertEqual(
            bench.runtime_link_reasons(
                disabled,
                health(),
                health(),
                100.0,
                allow_disabled=True,
            ),
            [],
        )

    def test_fault_and_nonzero_feedback_are_rejected(self) -> None:
        bad = state(
            status_flags=bench.STATUS_ODOM_INVALID | bench.STATUS_ESTOP_ACTIVE,
            vx_actual_mm_s=30,
        )
        reasons = bench.preflight_reasons([bad, bad, bad], health(), 100.0)
        self.assertTrue(any("ESTOP_ACTIVE" in reason for reason in reasons))
        self.assertTrue(any("vx_actual" in reason for reason in reasons))

    def test_link_and_parser_requirements_are_rejected(self) -> None:
        samples = [state(received_at=t) for t in (99.8, 99.85, 99.9)]
        reasons = bench.preflight_reasons(
            samples,
            health(session_ready=False, parser_crc_errors=1),
            100.0,
        )
        self.assertTrue(any("session_ready" in reason for reason in reasons))
        self.assertTrue(any("parser_crc_errors=1" in reason for reason in reasons))

    def test_state_timeout_is_detected(self) -> None:
        latest = state(received_at=99.0)
        reasons = bench.runtime_link_reasons(latest, health(), health(), 100.0)
        self.assertIn("BASE_STATE超过500ms未更新", reasons)

    def test_diagnostic_counter_increment_is_detected(self) -> None:
        reasons = bench.runtime_link_reasons(
            state(),
            health(parser_crc_errors=2),
            health(parser_crc_errors=1),
            100.0,
        )
        self.assertTrue(any("从1增加到2" in reason for reason in reasons))


class FeedbackTests(unittest.TestCase):
    def test_forward_reverse_and_rotation_directions(self) -> None:
        forward = state(
            vx_command_mm_s=30,
            vx_applied_mm_s=30,
            vx_actual_mm_s=30,
            left_velocity_mm_s=30,
            right_velocity_mm_s=30,
            control_mode=1,
        )
        reverse = state(
            vx_command_mm_s=-30,
            vx_applied_mm_s=-30,
            vx_actual_mm_s=-30,
            left_velocity_mm_s=-30,
            right_velocity_mm_s=-30,
            control_mode=1,
        )
        left = state(
            wz_command_mrad_s=80,
            wz_applied_mrad_s=80,
            wz_actual_mrad_s=80,
            left_velocity_mm_s=-12,
            right_velocity_mm_s=12,
            control_mode=1,
        )
        right = state(
            wz_command_mrad_s=-80,
            wz_applied_mrad_s=-80,
            wz_actual_mrad_s=-80,
            left_velocity_mm_s=12,
            right_velocity_mm_s=-12,
            control_mode=1,
        )
        for action, sample in (
            ("forward", forward),
            ("reverse", reverse),
            ("rotate_left", left),
            ("rotate_right", right),
        ):
            with self.subTest(action=action):
                self.assertEqual(bench.command_applied_reasons(action, sample), [])
                self.assertEqual(bench.direction_reasons(action, sample), [])
                self.assertEqual(
                    bench.motion_evidence_reasons(action, [sample]), []
                )

    def test_wrong_wheel_direction_is_reported(self) -> None:
        wrong = state(left_velocity_mm_s=12, right_velocity_mm_s=-12)
        reasons = bench.direction_reasons("rotate_left", wrong)
        self.assertTrue(any("左转方向异常" in reason for reason in reasons))

    def test_missing_actual_feedback_fails_evidence(self) -> None:
        command_only = state(vx_command_mm_s=30, vx_applied_mm_s=30)
        reasons = bench.motion_evidence_reasons("forward", [command_only])
        self.assertTrue(any("actual" in reason for reason in reasons))
        self.assertTrue(any("左右轮" in reason for reason in reasons))


class StopAndConflictTests(unittest.TestCase):
    def test_stop_needs_ten_frames_and_three_zero_feedback_frames(self) -> None:
        sequencer = bench.StopSequencer()
        for _ in range(9):
            sequencer.record_publish()
        for _ in range(3):
            sequencer.record_feedback(state())
        self.assertFalse(sequencer.complete)
        sequencer.record_publish()
        self.assertTrue(sequencer.complete)

    def test_nonzero_feedback_resets_stop_confirmation(self) -> None:
        sequencer = bench.StopSequencer(frames_sent=10)
        sequencer.record_feedback(state())
        sequencer.record_feedback(state())
        sequencer.record_feedback(state(vx_actual_mm_s=30))
        self.assertEqual(sequencer.zero_feedback_streak, 0)
        self.assertFalse(sequencer.complete)

    def test_other_velocity_publisher_is_rejected_but_own_is_allowed(self) -> None:
        own = "/protocol41_bench_motion"
        self.assertEqual(
            bench.publisher_conflict_reasons({bench.BENCH_TOPIC: [own]}, own),
            [],
        )
        reasons = bench.publisher_conflict_reasons(
            {
                bench.BENCH_TOPIC: [own, "/intruder"],
                "/cmd_vel_nav": ["/controller_server"],
            },
            own,
        )
        self.assertTrue(any("/cmd_vel_nav" in reason for reason in reasons))
        self.assertTrue(any("/intruder" in reason for reason in reasons))


class DiagnosticParsingTests(unittest.TestCase):
    def test_base_driver_diagnostic_is_selected_and_parsed(self) -> None:
        pairs = [
            types.SimpleNamespace(key="transport_connected", value="true"),
            types.SimpleNamespace(key="session_ready", value="true"),
            types.SimpleNamespace(key="parser_crc_errors", value="0"),
            types.SimpleNamespace(key="invalid_datagrams", value="0"),
            types.SimpleNamespace(key="unexpected_udp_sources", value="0"),
        ]
        message = types.SimpleNamespace(
            status=[
                types.SimpleNamespace(name="unrelated", values=[]),
                types.SimpleNamespace(
                    name="washbot_base_driver/protocol4.1",
                    # diagnostic_msgs/msg/DiagnosticStatus uses ROS ``byte``;
                    # this Humble Python mapping exposes it as a one-byte value.
                    level=b"\x01",
                    message="odom invalid",
                    values=pairs,
                ),
            ]
        )
        parsed = bench.diagnostic_health_from_array(message, 12.5)
        self.assertIsNotNone(parsed)
        assert parsed is not None
        self.assertTrue(parsed.transport_connected)
        self.assertTrue(parsed.session_ready)
        self.assertEqual(parsed.parser_crc_errors, 0)
        self.assertEqual(parsed.level, 1)


if __name__ == "__main__":
    unittest.main()
