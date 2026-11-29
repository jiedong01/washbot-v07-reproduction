#!/usr/bin/env python3

import argparse
import importlib.util
import pathlib
import struct
import sys
import types
import unittest


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "fake_mcu_protocol4.py"
)
SPEC = importlib.util.spec_from_file_location("fake_mcu_protocol4", MODULE_PATH)
fake = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = fake
SPEC.loader.exec_module(fake)

CHECKER_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "protocol43_ultrasonic_check.py"
)
CHECKER_SPEC = importlib.util.spec_from_file_location(
    "protocol43_ultrasonic_check",
    CHECKER_PATH,
)
checker = importlib.util.module_from_spec(CHECKER_SPEC)
assert CHECKER_SPEC.loader is not None
sys.modules[CHECKER_SPEC.name] = checker
CHECKER_SPEC.loader.exec_module(checker)

RECORDER_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "protocol43_obstacle_recorder.py"
)
RECORDER_SPEC = importlib.util.spec_from_file_location(
    "protocol43_obstacle_recorder",
    RECORDER_PATH,
)
recorder = importlib.util.module_from_spec(RECORDER_SPEC)
assert RECORDER_SPEC.loader is not None
sys.modules[RECORDER_SPEC.name] = recorder
RECORDER_SPEC.loader.exec_module(recorder)

ACCEPTANCE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "protocol43b_acceptance_check.py"
)
ACCEPTANCE_SPEC = importlib.util.spec_from_file_location(
    "protocol43b_acceptance_check",
    ACCEPTANCE_PATH,
)
acceptance = importlib.util.module_from_spec(ACCEPTANCE_SPEC)
assert ACCEPTANCE_SPEC.loader is not None
sys.modules[ACCEPTANCE_SPEC.name] = acceptance
ACCEPTANCE_SPEC.loader.exec_module(acceptance)


def controller(scenario: str, recover_after=None):
    instance = fake.FakeLowerController.__new__(fake.FakeLowerController)
    instance.boot_time = 100.0
    instance.ultrasonic_mm = [1500] * 4
    instance.args = argparse.Namespace(
        protocol43_scenario=scenario,
        protocol43_scenario_after=0.0,
        protocol43_recover_after=recover_after,
        forward_limit_mm_s=1000,
        reverse_limit_mm_s=1000,
        rotation_limit_mrad_s=600,
        ultrasonic_trigger_count=2,
        ultrasonic_release_count=5,
        ultrasonic_stop_distance_mm=300,
        ultrasonic_release_distance_mm=400,
    )
    instance.command_vx_m_s = 0.0
    instance.command_wz_rad_s = 0.0
    instance.applied_vx_m_s = 0.0
    instance.applied_wz_rad_s = 0.0
    instance.actual_vx_m_s = 0.0
    instance.actual_wz_rad_s = 0.0
    instance.control_mode = fake.MODE_STOP
    instance.safety_state = fake.SAFETY_NORMAL
    instance.status_flags = fake.STATUS_MOTOR_ENABLED | fake.STATUS_BRAKE_ACTIVE
    instance.ultrasonic_active_mask = 0
    instance.ultrasonic_stop_mask = 0
    instance.ultrasonic_fault_mask = 0
    instance.ultrasonic_trigger_counts = [0] * 4
    instance.ultrasonic_release_counts = [0] * 4
    instance.protocol43_physical_phase = None
    instance.protocol43_physical_frame = 0
    return instance


def unpack(instance, now=101.0):
    return struct.unpack(
        fake.ULTRASONIC_STATE_FORMAT,
        instance.ultrasonic_state_payload(now),
    )


def evidence_args(
    evidence_class="generic",
    minimum_samples=80,
    software_git_sha=None,
    software_worktree_dirty=None,
):
    return types.SimpleNamespace(
        duration=10.0,
        minimum_samples=minimum_samples,
        evidence_class=evidence_class,
        software_git_sha=software_git_sha,
        software_worktree_dirty=software_worktree_dirty,
    )


class Protocol43FakeMcuTests(unittest.TestCase):
    def test_protocol5_zero_gate_does_not_require_wheel_odom_or_motion_allowed(self):
        base_sample = {
            "safety_state": 0,
            "status_flags": 0,
            "vx_command_mm_s": 0,
            "wz_command_mrad_s": 0,
            "vx_applied_mm_s": 0,
            "wz_applied_mrad_s": 0,
            "vx_actual_mm_s": 0,
            "wz_actual_mrad_s": 0,
            "left_velocity_mm_s": 0,
            "right_velocity_mm_s": 0,
        }
        diagnostics = {
            "_level": 0,
            "protocol_version": "5.0",
            "ultrasonic_readiness_required": "true",
            "ultrasonic_ready": "true",
            "session_ready": "true",
            "motion_allowed": "false",
            "odometry_state": "INVALID",
            "fault_latched": "false",
            "protocol5_motion_inhibit_reasons": "0x00000002",
            "mode_transition_pending": "false",
        }
        node = types.SimpleNamespace(
            base=[{**base_sample, "t": index / 50.0} for index in range(101)],
            odom=[],
            ultrasonic=[],
            ranges=[[], [], [], []],
            diagnostics=diagnostics,
            diagnostic_samples=[diagnostics],
            scan=[],
            filtered_odom=[],
            maps=[],
        )

        failures = checker.evaluate(
            node,
            [f"ultrasonic_us{index}" for index in range(4)],
            0,
            protocol_version="5.0",
        )

        self.assertEqual(failures, [])

    def test_protocol5_base_state_gate_requires_fifty_hertz_profile(self):
        base_sample = {
            "safety_state": 0,
            "status_flags": 0,
            "vx_command_mm_s": 0,
            "wz_command_mrad_s": 0,
            "vx_applied_mm_s": 0,
            "wz_applied_mrad_s": 0,
            "vx_actual_mm_s": 0,
            "wz_actual_mrad_s": 0,
            "left_velocity_mm_s": 0,
            "right_velocity_mm_s": 0,
        }
        diagnostics = {
            "_level": 0,
            "protocol_version": "5.0",
            "ultrasonic_readiness_required": "true",
            "ultrasonic_ready": "true",
            "session_ready": "true",
            "motion_allowed": "true",
            "odometry_state": "VALID",
            "fault_latched": "false",
            "protocol5_motion_inhibit_reasons": "0x00000000",
            "mode_transition_pending": "false",
        }

        def failures_for_rate(rate_hz):
            node = types.SimpleNamespace(
                base=[
                    {**base_sample, "t": index / rate_hz}
                    for index in range(101)
                ],
                odom=[],
                ultrasonic=[],
                ranges=[[], [], [], []],
                diagnostics=diagnostics,
                diagnostic_samples=[diagnostics],
                scan=[],
                filtered_odom=[],
                maps=[],
            )
            return checker.evaluate(
                node,
                [f"ultrasonic_us{index}" for index in range(4)],
                0,
                protocol_version="5.0",
            )

        self.assertFalse(
            any("BASE_STATE rate below" in item for item in failures_for_rate(50.0))
        )
        self.assertTrue(
            any("BASE_STATE rate below" in item for item in failures_for_rate(20.0))
        )

    def test_supervised_recorder_names_the_managed_mixed_command(self):
        self.assertEqual(recorder.command_name(0.05, -0.10), "E")

    def test_supervised_recorder_contract_matches_acceptance_checker(self):
        self.assertEqual(
            recorder.RAW_ULTRASONIC_FIELDS,
            acceptance.REQUIRED_RAW_ULTRASONIC_FIELDS,
        )
        self.assertEqual(
            recorder.HOST_LOCK_DIAGNOSTIC_KEYS,
            acceptance.REQUIRED_HOST_LOCK_DIAGNOSTIC_FIELDS,
        )
        self.assertEqual(
            recorder.PROTOCOL_DIAGNOSTIC_KEYS,
            acceptance.REQUIRED_DIAGNOSTIC_FIELDS,
        )

    def test_diagnostic_counters_only_fail_when_the_window_increases(self):
        baseline = {
            key: "0" for key in checker.DIAGNOSTIC_ERROR_KEYS
        }
        baseline["invalid_payloads"] = "5"
        unchanged = checker.diagnostic_counter_statistics(
            [baseline, dict(baseline)]
        )
        self.assertEqual(unchanged["invalid_payloads"]["first"], 5)
        self.assertEqual(unchanged["invalid_payloads"]["last"], 5)
        self.assertEqual(unchanged["invalid_payloads"]["increase"], 0)

        increased_sample = dict(baseline)
        increased_sample["invalid_payloads"] = "6"
        increased = checker.diagnostic_counter_statistics(
            [baseline, increased_sample]
        )
        self.assertEqual(increased["invalid_payloads"]["increase"], 1)

    def test_supervised_recorder_preserves_raw_payload_and_host_diagnostics(self):
        message = types.SimpleNamespace(
            frame_seq=17,
            stamp_ms=1234,
            distance_mm=[101, 202, 303, 404],
            valid_mask=0x0F,
            active_mask=0x03,
            warning_mask=0x00,
            stop_mask=0x01,
            hard_stop_mask=0x00,
            fault_mask=0x00,
            safety_state=0x00,
            forward_limit_mm_s=0,
            reverse_limit_mm_s=0,
            rotation_limit_mrad_s=0,
        )
        sample = recorder.ultrasonic_sample(message, 1.25)
        self.assertEqual(
            set(sample),
            {"t", "seq", "stamp_ms", *recorder.RAW_ULTRASONIC_FIELDS},
        )
        self.assertEqual(sample["distance_mm"], message.distance_mm)
        self.assertEqual(sample["active_mask"], 0x03)
        self.assertEqual(sample["stop_mask"], 0x01)
        self.assertEqual(sample["safety_state"], 0x00)
        self.assertEqual(sample["forward_limit_mm_s"], 0)

        values = [
            types.SimpleNamespace(key=key, value=value)
            for key, value in (
                ("ultrasonic_stop_mask", "0x01"),
                ("host_ultrasonic_stop_lock_mask", "0x05"),
                ("host_ultrasonic_fault_lock_mask", "0x02"),
                (
                    "ultrasonic_last_error",
                    "stop_mask_safety_state_mismatch",
                ),
                ("invalid_payloads", "7"),
                ("host_ultrasonic_blocked_commands", "3"),
            )
        ]
        status = types.SimpleNamespace(level=2, message="invalid", values=values)
        diagnostic = recorder.protocol_diagnostic_sample(status)
        self.assertEqual(diagnostic["ultrasonic_stop_mask"], "0x01")
        self.assertEqual(
            diagnostic["host_ultrasonic_stop_lock_mask"], "0x05"
        )
        self.assertEqual(
            diagnostic["host_ultrasonic_fault_lock_mask"], "0x02"
        )
        self.assertEqual(
            diagnostic["ultrasonic_last_error"],
            "stop_mask_safety_state_mismatch",
        )
        self.assertEqual(diagnostic["invalid_payloads"], "7")
        self.assertEqual(
            diagnostic["host_ultrasonic_blocked_commands"], "3"
        )
        self.assertTrue(
            set(recorder.RAW_ULTRASONIC_FIELDS).isdisjoint(
                recorder.HOST_LOCK_DIAGNOSTIC_KEYS
            )
        )

    def test_formal_acceptance_requires_1000_samples_and_git_identity(self):
        parser = argparse.ArgumentParser(add_help=False)
        valid_sha = "a" * 40
        with self.assertRaises(SystemExit):
            checker.validate_evidence_contract(
                parser,
                evidence_args(
                    evidence_class="protocol43a_full_acceptance",
                    minimum_samples=999,
                    software_git_sha=valid_sha,
                    software_worktree_dirty="false",
                ),
            )
        with self.assertRaises(SystemExit):
            checker.validate_evidence_contract(
                parser,
                evidence_args(
                    evidence_class="protocol43a_full_acceptance",
                    minimum_samples=1000,
                    software_worktree_dirty="false",
                ),
            )
        args = evidence_args(
            evidence_class="protocol43a_full_acceptance",
            minimum_samples=1000,
            software_git_sha=valid_sha,
            software_worktree_dirty="true",
        )
        checker.validate_evidence_contract(parser, args)
        identity = checker.evidence_identity(args)
        self.assertEqual(identity["software_git_sha"], valid_sha)
        self.assertTrue(identity["software_worktree_dirty"])

    def test_short_gate_remains_independent_from_formal_acceptance(self):
        parser = argparse.ArgumentParser(add_help=False)
        args = evidence_args(
            evidence_class="protocol43b_short_gate",
            minimum_samples=60,
        )
        checker.validate_evidence_contract(parser, args)
        identity = checker.evidence_identity(args)
        self.assertEqual(identity["evidence_class"], "protocol43b_short_gate")
        self.assertIsNone(identity["software_git_sha"])
        self.assertIsNone(identity["software_worktree_dirty"])

    def test_git_sha_parser_rejects_abbreviated_commit(self):
        self.assertEqual(checker.git_commit_sha("A" * 40), "a" * 40)
        with self.assertRaises(argparse.ArgumentTypeError):
            checker.git_commit_sha("abc123")

    def test_four_healthy_channels(self):
        values = unpack(controller("normal"))
        self.assertEqual(values[1:5], (1500,) * 4)
        self.assertEqual(values[5], 0x0F)
        self.assertEqual(values[10], 0)
        self.assertEqual(values[11], fake.SAFETY_NORMAL)

    def test_directional_obstacle_scenarios(self):
        expected = {
            "front_obstacle": (0.05, 0.0, 0x03),
            "rear_obstacle": (-0.05, 0.0, 0x0C),
            "left_obstacle": (0.0, 0.10, 0x01),
            "right_obstacle": (0.0, -0.10, 0x08),
        }
        for scenario, (vx, wz, mask) in expected.items():
            with self.subTest(scenario=scenario):
                instance = controller(scenario)
                instance.command_vx_m_s = vx
                instance.command_wz_rad_s = wz
                instance.control_mode = fake.MODE_VELOCITY
                unpack(instance)
                values = unpack(instance, 101.05)
                expected_active = 0x0F if wz else mask
                self.assertEqual(values[6], expected_active)
                self.assertEqual(values[8], mask)
                self.assertEqual(values[11], fake.SAFETY_OBSTACLE_STOP)
                self.assertEqual(values[12:15], (0, 0, 0))

    def test_stop_uses_distance_and_requires_two_consecutive_frames(self):
        instance = controller("normal")
        instance.command_vx_m_s = 0.05
        instance.control_mode = fake.MODE_VELOCITY
        instance.ultrasonic_mm[0] = 300

        first = unpack(instance)
        self.assertEqual(first[1], 300)
        self.assertEqual(first[8], 0)

        instance.ultrasonic_mm[0] = 301
        second = unpack(instance, 101.05)
        self.assertEqual(second[8], 0)

        instance.ultrasonic_mm[0] = 300
        third = unpack(instance, 101.10)
        fourth = unpack(instance, 101.15)
        self.assertEqual(third[8], 0)
        self.assertEqual(fourth[8], 0x01)

    def test_mixed_translation_rotation_uses_all_sensors(self):
        instance = controller("rear_obstacle")
        instance.command_vx_m_s = 0.05
        instance.command_wz_rad_s = 0.10
        instance.control_mode = fake.MODE_VELOCITY
        unpack(instance)
        values = unpack(instance, 101.05)
        self.assertEqual(values[6], 0x0F)
        self.assertEqual(values[8], 0x0C)
        self.assertEqual(instance.actual_vx_m_s, 0.0)
        self.assertEqual(instance.actual_wz_rad_s, 0.0)

    def test_front_obstacle_blocks_forward_but_allows_reverse(self):
        instance = controller("front_obstacle")
        instance.command_vx_m_s = 0.05
        instance.control_mode = fake.MODE_VELOCITY
        unpack(instance)
        unpack(instance, 101.05)
        self.assertEqual(instance.ultrasonic_stop_mask, 0x03)
        self.assertEqual(instance.actual_vx_m_s, 0.0)

        instance.command_vx_m_s = -0.05
        instance.applied_vx_m_s = -0.05
        instance.actual_vx_m_s = -0.05
        instance.control_mode = fake.MODE_VELOCITY
        instance._apply_protocol43_direction_gate(101.10)
        self.assertEqual(instance.actual_vx_m_s, -0.05)

    def test_rear_obstacle_blocks_reverse_but_allows_forward(self):
        instance = controller("rear_obstacle")
        instance.command_vx_m_s = -0.05
        instance.control_mode = fake.MODE_VELOCITY
        unpack(instance)
        unpack(instance, 101.05)
        self.assertEqual(instance.ultrasonic_stop_mask, 0x0C)
        self.assertEqual(instance.actual_vx_m_s, 0.0)

        instance.command_vx_m_s = 0.05
        instance.applied_vx_m_s = 0.05
        instance.actual_vx_m_s = 0.05
        instance.control_mode = fake.MODE_VELOCITY
        instance._apply_protocol43_direction_gate(101.10)
        self.assertEqual(instance.actual_vx_m_s, 0.05)

    def test_single_and_multiple_faults_use_ffff(self):
        for scenario, fault_mask in (
            ("single_fault", 0x01),
            ("multi_fault", 0x09),
        ):
            with self.subTest(scenario=scenario):
                values = unpack(controller(scenario))
                self.assertEqual(values[10], fault_mask)
                self.assertEqual(values[5], (~fault_mask) & 0x0F)
                for index in range(4):
                    if fault_mask & (1 << index):
                        self.assertEqual(values[index + 1], 0xFFFF)

    def test_single_fault_gates_corresponding_direction(self):
        instance = controller("single_fault")
        unpack(instance)
        instance.command_vx_m_s = 0.05
        instance.applied_vx_m_s = 0.05
        instance.actual_vx_m_s = 0.05
        instance.control_mode = fake.MODE_VELOCITY
        instance._apply_protocol43_direction_gate(101.05)
        self.assertEqual(instance.actual_vx_m_s, 0.0)

        instance.command_vx_m_s = -0.05
        instance.applied_vx_m_s = -0.05
        instance.actual_vx_m_s = -0.05
        instance.control_mode = fake.MODE_VELOCITY
        instance._apply_protocol43_direction_gate(101.10)
        self.assertEqual(instance.actual_vx_m_s, -0.05)

    def test_illegal_distance_scenario_is_deliberately_inconsistent(self):
        values = unpack(controller("illegal_distance"))
        self.assertEqual(values[1], 0)
        self.assertEqual(values[5] & 0x01, 0)
        self.assertEqual(values[10] & 0x01, 0x01)

    def test_stop_limit_mismatch_preserves_nonzero_limits(self):
        values = unpack(controller("stop_limit_mismatch"))
        self.assertEqual(values[1], 80)
        self.assertEqual(values[8], 0x01)
        self.assertEqual(values[11], fake.SAFETY_OBSTACLE_STOP)
        self.assertEqual(values[12:15], (1000, 1000, 600))

    def test_release_requires_five_valid_frames_above_release_distance(self):
        instance = controller("front_obstacle", recover_after=0.5)
        instance.ultrasonic_stop_mask = 0x03
        instance.command_vx_m_s = 0.0
        for index in range(4):
            values = unpack(instance, 101.0 + index * 0.05)
            self.assertEqual(values[8], 0x03)
        released = unpack(instance, 101.20)
        self.assertEqual(released[8], 0)
        self.assertEqual(released[11], fake.SAFETY_NORMAL)
        self.assertEqual(released[12:15], (1000, 1000, 600))

    def test_invalid_frame_resets_release_count(self):
        instance = controller("release_invalid", recover_after=2.0)
        instance.ultrasonic_stop_mask = 0x01
        instance.command_vx_m_s = 0.0

        for index in range(7):
            values = unpack(instance, 102.0 + index * 0.05)
            self.assertEqual(values[8], 0x01)
        released = unpack(instance, 102.35)
        self.assertEqual(released[8], 0)

    def test_threshold_jitter_resets_trigger_count(self):
        instance = controller("threshold_jitter")
        instance.command_vx_m_s = 0.05
        instance.control_mode = fake.MODE_VELOCITY
        stop_masks = [unpack(instance, 101.0 + index * 0.05)[8] for index in range(4)]
        self.assertEqual(stop_masks, [0, 0, 0, 0x01])

    def test_acceptance_sequence_statistics_handle_wrap_gap_and_duplicate(self):
        samples = [
            {"seq": 65534},
            {"seq": 65535},
            {"seq": 0},
            {"seq": 2},
            {"seq": 2},
            {"seq": 1},
        ]
        statistics = checker.sequence_statistics(samples)
        self.assertEqual(statistics["inferred_missing_frames"], 1)
        self.assertEqual(statistics["duplicate_frames"], 1)
        self.assertEqual(statistics["old_or_out_of_order_frames"], 1)
        self.assertEqual(statistics["sequence_wraps"], 1)

    def test_acceptance_ultrasonic_statistics_cover_masks_and_channels(self):
        samples = [
            {
                "t": 0.00,
                "seq": 10,
                "stamp_ms": 1000,
                "distance_mm": [100, 200, 300, 400],
                "valid_mask": 0x0F,
                "fault_mask": 0,
                "active_mask": 0x03,
                "stop_mask": 0,
                "warning_mask": 0,
                "hard_stop_mask": 0,
            },
            {
                "t": 0.05,
                "seq": 11,
                "stamp_ms": 1050,
                "distance_mm": [110, 210, 310, 410],
                "valid_mask": 0x0F,
                "fault_mask": 0,
                "active_mask": 0x0F,
                "stop_mask": 1,
                "warning_mask": 0,
                "hard_stop_mask": 0,
            },
            {
                "t": 0.10,
                "seq": 12,
                "stamp_ms": 1100,
                "distance_mm": [0xFFFF, 220, 320, 420],
                "valid_mask": 0x0E,
                "fault_mask": 1,
                "active_mask": 0x0F,
                "stop_mask": 0,
                "warning_mask": 0,
                "hard_stop_mask": 0,
            },
        ]
        statistics = checker.ultrasonic_statistics(samples)
        self.assertAlmostEqual(statistics["frequency_hz"], 20.0)
        self.assertEqual(statistics["semantic_invalid_samples"], 0)
        self.assertEqual(statistics["stop_mask_nonzero_samples"], 1)
        self.assertEqual(statistics["mask_changes"]["valid_mask"], 1)
        self.assertEqual(statistics["mask_changes"]["fault_mask"], 1)
        self.assertEqual(statistics["mask_changes"]["active_mask"], 1)
        self.assertEqual(statistics["mask_changes"]["stop_mask"], 2)
        channel = statistics["channels"][0]
        self.assertEqual(channel["valid_bit_samples"], 2)
        self.assertEqual(channel["fault_bit_samples"], 1)
        self.assertEqual(channel["invalid_ffff_samples"], 1)
        self.assertEqual(channel["valid_distance_mm"]["minimum"], 100)
        self.assertEqual(channel["valid_distance_mm"]["maximum"], 110)
        self.assertEqual(channel["valid_distance_mm"]["mean"], 105)
        self.assertEqual(
            channel["valid_distance_mm"]["standard_deviation"],
            5,
        )

    def test_acceptance_json_safe_replaces_nonfinite_values(self):
        evidence = {
            "finite": 1.5,
            "values": [float("nan"), float("inf"), -float("inf")],
        }
        self.assertEqual(
            checker.json_safe(evidence),
            {"finite": 1.5, "values": [None, None, None]},
        )

    def test_mapping_profile_requires_scan_filtered_odom_and_map(self):
        base = {
            "t": 0.0,
            "seq": 1,
            "safety_state": 0,
            "status_flags": 0,
            "vx_command_mm_s": 0,
            "wz_command_mrad_s": 0,
            "vx_applied_mm_s": 0,
            "wz_applied_mrad_s": 0,
            "vx_actual_mm_s": 0,
            "wz_actual_mrad_s": 0,
            "left_velocity_mm_s": 0,
            "right_velocity_mm_s": 0,
        }
        ultrasonic = {
            "t": 0.0,
            "seq": 1,
            "stamp_ms": 1,
            "distance_mm": [1000] * 4,
            "valid_mask": 0x0F,
            "fault_mask": 0,
            "active_mask": 0,
            "stop_mask": 0,
            "warning_mask": 0,
            "hard_stop_mask": 0,
            "safety_state": 0,
        }
        range_sample = {
            "t": 0.0,
            "frame_id": "ultrasonic_us0",
            "header_stamp_ns": 1,
            "range": 1.0,
            "radiation_type": checker.Range.ULTRASOUND,
            "field_of_view": 0.1,
            "min_range": 0.02,
            "max_range": 4.0,
        }
        node = types.SimpleNamespace(
            base=[base],
            odom=[0.0],
            ultrasonic=[ultrasonic],
            ranges=[
                [{**range_sample, "frame_id": f"ultrasonic_us{index}"}]
                for index in range(4)
            ],
            diagnostics={
                "_level": 0,
                "protocol_version": "4.3",
                "ultrasonic_readiness_required": "true",
                "ultrasonic_ready": "true",
                "session_ready": "true",
                "motion_allowed": "true",
                "odometry_state": "VALID",
                "fault_latched": "false",
            },
            scan=[{
                "frame_id": "rplidar_link",
                "stamp_ns": 1,
                "finite_ranges": 10,
            }],
            filtered_odom=[{
                "frame_id": "odom",
                "child_frame_id": "base_footprint",
                "stamp_ns": 1,
            }],
            maps=[{
                "frame_id": "map",
                "width": 10,
                "height": 10,
                "resolution": 0.05,
            }],
        )

        failures = checker.evaluate(
            node,
            [f"ultrasonic_us{index}" for index in range(4)],
            1,
            profile="mapping",
            minimum_scan_samples=1,
            minimum_filtered_odom_samples=1,
            minimum_map_samples=1,
        )

        self.assertEqual(failures, [])
        node.maps = []
        failures = checker.evaluate(
            node,
            [f"ultrasonic_us{index}" for index in range(4)],
            1,
            profile="mapping",
            minimum_scan_samples=1,
            minimum_filtered_odom_samples=1,
            minimum_map_samples=1,
        )
        self.assertIn("/map samples below minimum", failures)


if __name__ == "__main__":
    unittest.main()
