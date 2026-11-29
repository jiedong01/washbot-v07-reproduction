#!/usr/bin/env python3

import dataclasses
import importlib.util
import pathlib
import sys
import types
import unittest


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "protocol41_keyboard_teleop.py"
)
SPEC = importlib.util.spec_from_file_location("protocol41_keyboard_teleop", MODULE_PATH)
teleop = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = teleop
SPEC.loader.exec_module(teleop)


def snapshot(**changes):
    base = teleop.StateSnapshot(
        stamp_monotonic=1.0,
        frame_seq=1,
        session_id_echo=2,
        cmd_seq_echo=3,
        cmd_age_ms=10,
        vx_command_mm_s=0,
        wz_command_mrad_s=0,
        vx_applied_mm_s=0,
        wz_applied_mrad_s=0,
        vx_actual_mm_s=0,
        wz_actual_mrad_s=0,
        left_velocity_mm_s=0,
        right_velocity_mm_s=0,
        control_mode=teleop.MODE_STOP,
        safety_state=6,
        status_flags=teleop.STATUS_ODOM_INVALID,
    )
    return dataclasses.replace(base, **changes)


def ultrasonic(**changes):
    base = teleop.UltrasonicSnapshot(
        stamp_monotonic=1.0,
        frame_seq=1,
        distance_mm=(1500, 1500, 1500, 1500),
        valid_mask=0x0F,
        active_mask=0,
        stop_mask=0,
        hard_stop_mask=0,
        fault_mask=0,
        safety_state=0,
    )
    return dataclasses.replace(base, **changes)


class KeyboardMappingTest(unittest.TestCase):
    def test_motion_keys_hold_expected_commands(self):
        state = teleop.ControlState()
        expected = {
            "w": (0.05, 0.0),
            "s": (-0.05, 0.0),
            "a": (0.0, 0.10),
            "d": (0.0, -0.10),
        }
        for key, command in expected.items():
            with self.subTest(key=key):
                self.assertEqual(teleop.interpret_key(key, state).command(), command)

    def test_protocol43_mixed_key_requires_explicit_enable(self):
        state = teleop.ControlState()
        self.assertEqual(teleop.interpret_key("e", state), state)
        mixed = teleop.interpret_key(
            "e", state, allow_protocol43_mixed=True
        )
        self.assertEqual(mixed.command(), (0.05, -0.10))

    def test_stop_and_quit_clear_command(self):
        moving = teleop.interpret_key("w", teleop.ControlState())
        for key in (" ", "x", "X"):
            with self.subTest(key=key):
                self.assertEqual(teleop.interpret_key(key, moving).command(), (0.0, 0.0))
        quitting = teleop.interpret_key("q", moving)
        self.assertTrue(quitting.quit_requested)
        self.assertEqual(quitting.command(), (0.0, 0.0))

    def test_speed_adjustment_clamps_and_updates_held_motion(self):
        state = teleop.interpret_key("w", teleop.ControlState())
        state = teleop.interpret_key("r", state)
        self.assertEqual(state.command(), (0.06, 0.0))
        for _ in range(100):
            state = teleop.interpret_key("r", state)
        self.assertEqual(state.linear_speed, teleop.MAX_LINEAR_SPEED)
        for _ in range(100):
            state = teleop.interpret_key("f", state)
        self.assertEqual(state.linear_speed, teleop.MIN_LINEAR_SPEED)

        state = teleop.interpret_key("a", state)
        state = teleop.interpret_key("t", state)
        self.assertEqual(state.command(), (0.0, 0.15))
        for _ in range(100):
            state = teleop.interpret_key("g", state)
        self.assertEqual(state.angular_speed, teleop.MIN_ANGULAR_SPEED)


class Protocol41StateTest(unittest.TestCase):
    def test_protocol5_uses_only_communication_diagnostic(self):
        self.assertTrue(
            teleop.is_required_protocol_diagnostic(
                "washbot_base_driver/protocol5/communication", "5.0"
            )
        )
        self.assertFalse(
            teleop.is_required_protocol_diagnostic(
                "washbot_base_driver/protocol5/errors", "5.0"
            )
        )
        self.assertFalse(
            teleop.is_required_protocol_diagnostic(
                "washbot_base_driver/protocol4.4", "5.0"
            )
        )

    def test_protocol5_rearm_ack_is_once_per_generation(self):
        published = []
        publisher = types.SimpleNamespace(publish=published.append)
        harness = types.SimpleNamespace(
            _required_protocol_version="5.0",
            _communication_rearm_publisher=publisher,
            _last_rearm_generation=None,
        )
        message = teleop.BaseLinkState()
        message.communication_ready = True
        message.communication_rearm_required = True
        message.command_generation = 42

        teleop.Protocol41KeyboardTeleop._on_link_state(harness, message)
        teleop.Protocol41KeyboardTeleop._on_link_state(harness, message)

        self.assertEqual(len(published), 1)
        self.assertEqual(published[0].data, 42)

    def test_disabled_with_only_odom_invalid_is_not_a_real_fault(self):
        self.assertEqual(teleop.blocking_state_reasons(snapshot()), [])

    def test_mapping_mode_requires_valid_odometry(self):
        reasons = teleop.blocking_state_reasons(
            snapshot(), require_valid_odom=True
        )
        self.assertEqual(reasons, ["ODOM_INVALID"])

    def test_estop_and_driver_faults_block_motion(self):
        sample = snapshot(
            safety_state=5,
            status_flags=(
                teleop.STATUS_ODOM_INVALID
                | teleop.STATUS_ESTOP_ACTIVE
                | teleop.STATUS_LEFT_DRIVER_FAULT
            ),
        )
        reasons = teleop.blocking_state_reasons(sample)
        self.assertIn("ESTOP", reasons)
        self.assertIn("ESTOP_ACTIVE", reasons)
        self.assertIn("LEFT_DRIVER_FAULT", reasons)
        self.assertNotIn("ODOM_INVALID", reasons)

    def test_lower_rejection_requires_received_nonzero_and_not_velocity_mode(self):
        self.assertTrue(
            teleop.lower_controller_rejected(snapshot(vx_command_mm_s=50))
        )
        self.assertFalse(
            teleop.lower_controller_rejected(
                snapshot(
                    vx_command_mm_s=50,
                    vx_applied_mm_s=50,
                    control_mode=teleop.MODE_VELOCITY,
                )
            )
        )
        self.assertFalse(teleop.lower_controller_rejected(snapshot()))


class Protocol43DirectionGateTest(unittest.TestCase):
    @staticmethod
    def interlocks(sample, motion, *, require_clear=False, base=None):
        harness = types.SimpleNamespace(
            _require_protocol43=True,
            _required_protocol_version="4.3",
            _ultrasonic_snapshot=dataclasses.replace(
                sample, stamp_monotonic=teleop.time.monotonic()
            ),
            _snapshot=base,
        )
        return teleop.Protocol41KeyboardTeleop._protocol43_interlocks(
            harness, motion, require_clear=require_clear
        )

    def test_formal_direction_masks(self):
        self.assertEqual(teleop.ultrasonic_motion_mask("forward"), 0x03)
        self.assertEqual(teleop.ultrasonic_motion_mask("reverse"), 0x0C)
        self.assertEqual(teleop.ultrasonic_motion_mask("left"), 0x0F)
        self.assertEqual(teleop.ultrasonic_motion_mask("right"), 0x0F)
        self.assertEqual(
            teleop.ultrasonic_motion_mask("mixed_forward_right"), 0x0F
        )
        self.assertEqual(teleop.ultrasonic_motion_mask("stop"), 0)

    def test_front_stop_blocks_forward_but_allows_reverse(self):
        sample = ultrasonic(stop_mask=0x03, active_mask=0x03, safety_state=2)
        self.assertTrue(
            teleop.protocol43_direction_reasons(sample, "forward")
        )
        self.assertEqual(
            teleop.protocol43_direction_reasons(sample, "reverse"), []
        )

    def test_rear_stop_blocks_reverse_but_allows_forward(self):
        sample = ultrasonic(stop_mask=0x0C, active_mask=0x0C, safety_state=2)
        self.assertTrue(
            teleop.protocol43_direction_reasons(sample, "reverse")
        )
        self.assertEqual(
            teleop.protocol43_direction_reasons(sample, "forward"), []
        )

    def test_rotation_uses_all_four_channels(self):
        for bit in (1, 2, 4, 8):
            with self.subTest(bit=bit):
                sample = ultrasonic(stop_mask=bit, safety_state=2)
                self.assertTrue(
                    teleop.protocol43_direction_reasons(sample, "left")
                )
                self.assertTrue(
                    teleop.protocol43_direction_reasons(sample, "right")
                )

    def test_mixed_motion_uses_all_four_channels(self):
        for bit in (1, 2, 4, 8):
            with self.subTest(bit=bit):
                sample = ultrasonic(stop_mask=bit, safety_state=2)
                self.assertTrue(
                    teleop.protocol43_direction_reasons(
                        sample, "mixed_forward_right"
                    )
                )

    def test_single_fault_gates_only_affected_direction(self):
        front_fault = ultrasonic(valid_mask=0x3E, fault_mask=0x01)
        self.assertTrue(
            teleop.protocol43_direction_reasons(front_fault, "forward")
        )
        self.assertEqual(
            teleop.protocol43_direction_reasons(front_fault, "reverse"), []
        )

    def test_runtime_front_fault_allows_reverse_escape(self):
        front_fault = ultrasonic(valid_mask=0x3E, fault_mask=0x01)
        self.assertTrue(self.interlocks(front_fault, "forward"))
        self.assertEqual(self.interlocks(front_fault, "reverse"), [])

    def test_runtime_rear_fault_allows_forward_escape(self):
        rear_fault = ultrasonic(valid_mask=0x3B, fault_mask=0x04)
        self.assertTrue(self.interlocks(rear_fault, "reverse"))
        self.assertEqual(self.interlocks(rear_fault, "forward"), [])

    def test_startup_gate_still_requires_all_channels_clear(self):
        front_fault = ultrasonic(valid_mask=0x3E, fault_mask=0x01)
        reasons = self.interlocks(front_fault, "stop", require_clear=True)
        self.assertIn("valid_mask=0x3E", reasons)
        self.assertIn("fault_mask=0x01", reasons)

    def test_stale_status_still_blocks_escape_direction(self):
        front_fault = ultrasonic(valid_mask=0x3E, fault_mask=0x01)
        stale_base = snapshot(
            stamp_monotonic=teleop.time.monotonic(),
            safety_state=0,
            status_flags=teleop.STATUS_ULTRASONIC_STALE,
        )
        self.assertIn(
            "ULTRASONIC_STALE",
            self.interlocks(front_fault, "reverse", base=stale_base),
        )


class ArgumentTest(unittest.TestCase):
    def test_mapping_safety_flags_are_opt_in(self):
        parsed = teleop.parse_args(
            ["--require-valid-odom", "--fixed-speed", "--require-protocol43"]
        )
        self.assertTrue(parsed.require_valid_odom)
        self.assertTrue(parsed.fixed_speed)
        self.assertTrue(parsed.require_protocol43)

    def test_protocol5_safety_flag_is_explicit(self):
        parsed = teleop.parse_args(["--fixed-speed", "--require-protocol5"])
        self.assertTrue(parsed.fixed_speed)
        self.assertTrue(parsed.require_protocol5)


class Protocol5DirectionGateTest(unittest.TestCase):
    def test_forward_uses_us1_and_us2(self):
        self.assertEqual(
            teleop.protocol5_ultrasonic_motion_mask("forward"), 0x06
        )
        sample = ultrasonic(stop_mask=0x02, active_mask=0x06)
        self.assertTrue(teleop.protocol5_direction_reasons(sample, "forward"))
        side_only = ultrasonic(stop_mask=0x01, active_mask=0x01)
        self.assertEqual(
            teleop.protocol5_direction_reasons(side_only, "forward"), []
        )

    def test_reverse_is_rejected_without_rear_safety_source(self):
        reasons = teleop.protocol5_direction_reasons(ultrasonic(), "reverse")
        self.assertTrue(any("禁止反向" in reason for reason in reasons))

    def test_hard_stop_blocks_every_direction(self):
        sample = ultrasonic(hard_stop_mask=0x01)
        for motion in ("forward", "left", "right", "mixed_forward_right"):
            with self.subTest(motion=motion):
                self.assertTrue(
                    teleop.protocol5_direction_reasons(sample, motion)
                )


if __name__ == "__main__":
    unittest.main()
