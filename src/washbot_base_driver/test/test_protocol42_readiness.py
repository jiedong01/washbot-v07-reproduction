#!/usr/bin/env python3

import argparse
import copy
import importlib.util
import pathlib
import subprocess
import sys
import types
import unittest


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "protocol42_odom_check.py"
)
SPEC = importlib.util.spec_from_file_location(
    "protocol42_odom_check",
    MODULE_PATH,
)
protocol42 = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = protocol42
SPEC.loader.exec_module(protocol42)
DEBUG_SH = MODULE_PATH.parents[3] / "debug.sh"


def arguments(profile="base", **overrides):
    values = {
        "profile": profile,
        "duration": 2.0,
        "record_only": False,
        "require_scan": False,
        "minimum_base_samples": 20,
        "minimum_odom_samples": 20,
        "minimum_scan_samples": 5,
        "minimum_rate": 10.0,
        "maximum_rate": 60.0,
        "protocol_version": "4.2",
        "max_static_position_drift": 0.02,
        "max_static_yaw_drift": 0.03,
        "max_static_tick_drift": 20,
        "expected_odom_frame": "odom",
        "expected_base_frame": "base_link",
        "expected_ekf_base_frame": "base_footprint",
        "expected_scan_frame": "rplidar_link",
        "expect_scan": "default",
        "expect_rsp": "default",
        "expect_ekf": "default",
        "expect_slam": "default",
    }
    values.update(overrides)
    return argparse.Namespace(**values)


def odom_sample(index, child_frame="base_link"):
    return {
        "received": index * 0.05,
        "stamp_ns": 1_000_000_000 + index * 50_000_000,
        "frame_id": "odom",
        "child_frame_id": child_frame,
        "x_m": 0.0,
        "y_m": 0.0,
        "z_m": 0.0,
        "orientation_x": 0.0,
        "orientation_y": 0.0,
        "orientation_z": 0.0,
        "orientation_w": 1.0,
        "vx_m_s": 0.0,
        "vy_m_s": 0.0,
        "vz_m_s": 0.0,
        "wx_rad_s": 0.0,
        "wy_rad_s": 0.0,
        "wz_rad_s": 0.0,
    }


def diagnostic(tx_frames, base_state_frames, protocol_version="4.2"):
    return {
        "protocol_version": protocol_version,
        "transport_connected": "true",
        "session_ready": "true",
        "odometry_state": "VALID",
        "wheel_odom_valid": "true",
        "safety_state": "0",
        "status_flags": "0x1",
        "fault_latched": "false",
        "tx_frames": str(tx_frames),
        "base_state_frames": str(base_state_frames),
        "tx_failures": "0",
        "parser_crc_errors": "0",
        "parser_version_errors": "0",
        "parser_length_errors": "0",
        "invalid_datagrams": "0",
        "invalid_payloads": "0",
        "unexpected_udp_sources": "0",
    }


def healthy_evidence():
    base = []
    for index in range(21):
        base.append(
            {
                "received": index * 0.05,
                "frame_seq": index + 1,
                "boot_id": 1,
                "session_id_echo": 123,
                "cmd_seq_echo": index + 1,
                "stamp_ms": 1000 + index * 50,
                "x_m": 0.0,
                "y_m": 0.0,
                "yaw_rad": 0.0,
                "left_velocity_m_s": 0.0,
                "right_velocity_m_s": 0.0,
                "left_ticks": 10,
                "right_ticks": 10,
                "safety_state": 0,
                "status_flags": 1,
            }
        )
    return types.SimpleNamespace(
        base=base,
        odom=[odom_sample(index) for index in range(21)],
        scan=[
            {
                "received": index * 0.1,
                "stamp_ns": 2_000_000_000 + index * 100_000_000,
                "frame_id": "rplidar_link",
                "finite_ranges": 100,
            }
            for index in range(11)
        ],
        ekf_odom=[
            odom_sample(index, child_frame="base_footprint")
            for index in range(21)
        ],
        diagnostics=[
            diagnostic(100, 100),
            diagnostic(140, 140),
        ],
    )


def graph_for(profile):
    graph = {
        "error": "",
        "nodes": [
            "/base_driver_node",
            "/protocol42_readiness_check",
        ],
        "wheel_publishers": ["/base_driver_node"],
        "scan_publishers": [],
        "ekf_publishers": [],
        "map_publishers": [],
        "cmd_subscriptions": ["/base_driver_node"],
        "speed_publishers": {
            topic: [] for topic in protocol42.SPEED_TOPICS
        },
    }
    if profile in ("joint", "ekf", "mapping", "mode24"):
        graph["nodes"].extend(
            ["/robot_state_publisher", "/sllidar_node"]
        )
        graph["scan_publishers"] = ["/sllidar_node"]
    if profile in ("ekf", "mapping", "mode24"):
        graph["nodes"].append("/ekf_filter_node")
        graph["ekf_publishers"] = ["/ekf_filter_node"]
    if profile in ("mapping", "mode24"):
        graph["nodes"].append("/slam_toolbox")
        graph["map_publishers"] = ["/slam_toolbox"]
    return graph


def evaluate(profile="base", evidence=None, graph=None, **overrides):
    return protocol42.evaluate_protocol42(
        evidence or healthy_evidence(),
        arguments(profile, **overrides),
        graph or graph_for(profile),
    )


class Protocol42ReadinessTest(unittest.TestCase):
    def mapping_lifecycle_action(self, mode, record_valid, os_count):
        command = (
            "source <(sed "
            "'/^if \\[ -n \"${1:-}\" \\]; then/,$d' "
            f"{DEBUG_SH}); "
            "mapping_base_lifecycle_action "
            f"{mode} {record_valid} {os_count}"
        )
        result = subprocess.run(
            ["bash", "-lc", command],
            check=False,
            capture_output=True,
            text=True,
        )
        return result.returncode, result.stdout.strip()

    def test_dds_first_query_failure_then_success(self):
        failed = {"error": "temporary DDS timeout"}
        succeeded = graph_for("base")
        results = iter([failed, succeeded])
        result = protocol42.retry_graph_snapshot(
            2,
            lambda: copy.deepcopy(next(results)),
        )
        self.assertEqual(result["error"], "")
        self.assertEqual(result["attempts_used"], 2)

    def test_publisher_and_real_messages_pass(self):
        result = evaluate("base")
        self.assertEqual(result["result"], "PASS")
        self.assertEqual(result["odom_samples"], 21)

    def test_publisher_without_real_message_fails(self):
        evidence = healthy_evidence()
        evidence.odom = []
        result = evaluate("base", evidence=evidence)
        self.assertTrue(
            any(
                "/wheel/odom在指定时间内没有收到" in failure
                for failure in result["failures"]
            )
        )

    def test_missing_publisher_is_distinct_from_missing_message(self):
        graph = graph_for("base")
        graph["wheel_publishers"] = []
        result = evaluate("base", graph=graph)
        self.assertIn(
            "/wheel/odom publisher数量为0",
            result["failures"],
        )

    def test_base_driver_not_running_fails(self):
        graph = graph_for("base")
        graph["nodes"].remove("/base_driver_node")
        graph["wheel_publishers"] = []
        graph["cmd_subscriptions"] = []
        result = evaluate("base", graph=graph)
        self.assertIn("base_driver节点未运行", result["failures"])

    def test_odom_invalid_fails(self):
        evidence = healthy_evidence()
        for sample in evidence.base:
            sample["status_flags"] |= protocol42.ODOM_INVALID
        evidence.diagnostics[-1]["odometry_state"] = "INVALID"
        result = evaluate("base", evidence=evidence)
        self.assertTrue(
            any(
                "底盘里程计状态不是VALID" in failure
                for failure in result["failures"]
            )
        )

    def test_base_fault_fails(self):
        evidence = healthy_evidence()
        for sample in evidence.base:
            sample["status_flags"] |= 1 << 7
        evidence.diagnostics[-1]["status_flags"] = hex(1 | (1 << 7))
        result = evaluate("base", evidence=evidence)
        self.assertTrue(
            any("检测到底盘故障" in failure for failure in result["failures"])
        )

    def test_normal_cold_start_profiles_pass_in_order(self):
        status, action = self.mapping_lifecycle_action("idle", "false", 0)
        self.assertEqual(status, 0)
        self.assertEqual(action, "start")
        for profile in ("base", "joint", "ekf", "mapping"):
            with self.subTest(profile=profile):
                result = evaluate(profile)
                self.assertEqual(result["result"], "PASS")

    def test_mode13_runtime_mapping_preflight_passes(self):
        status, action = self.mapping_lifecycle_action(
            "real_joint",
            "true",
            1,
        )
        self.assertEqual(status, 0)
        self.assertEqual(action, "reuse")
        result = evaluate(
            "mapping-preflight",
            graph=graph_for("joint"),
            expect_scan="present",
            expect_rsp="present",
            expect_ekf="absent",
            expect_slam="absent",
        )
        self.assertEqual(result["result"], "PASS")

    def test_mode24_still_passes(self):
        result = evaluate("mode24")
        self.assertEqual(result["result"], "PASS")

    def test_mode24_other_speed_publisher_fails(self):
        graph = graph_for("mode24")
        graph["speed_publishers"]["/cmd_vel_real_test"] = [
            "/unexpected_teleop"
        ]
        result = evaluate("mode24", graph=graph)
        self.assertTrue(
            any(
                "检测到速度publisher" in failure
                for failure in result["failures"]
            )
        )

    def test_protocol5_merged_diagnostics_and_50hz_pass(self):
        evidence = healthy_evidence()
        for index, sample in enumerate(evidence.base):
            sample["received"] = index * 0.02
        for index, sample in enumerate(evidence.odom):
            sample["received"] = index * 0.02
        evidence.diagnostics = [
            diagnostic(100, 100, protocol_version="5.0"),
            diagnostic(150, 150, protocol_version="5.0"),
        ]
        result = evaluate(
            "mapping-preflight",
            evidence=evidence,
            protocol_version="5.0",
            maximum_rate=60.0,
            expect_scan="absent",
            expect_rsp="absent",
            expect_ekf="absent",
            expect_slam="absent",
        )
        self.assertEqual(result["result"], "PASS", result["failures"])

    def test_protocol5_rejects_wrong_version_label(self):
        evidence = healthy_evidence()
        evidence.diagnostics = [
            diagnostic(100, 100, protocol_version="5.0"),
            diagnostic(150, 150, protocol_version="5.0"),
        ]
        result = evaluate("base", evidence=evidence, protocol_version="4.2")
        self.assertTrue(
            any(
                "base_driver诊断不是Protocol 4.2" in failure
                for failure in result["failures"]
            )
        )

    def test_arrow_fov_stitch_scan_publisher_passes(self):
        graph = graph_for("joint")
        graph["nodes"].append("/scan_fov_stitch")
        graph["scan_publishers"] = ["/scan_fov_stitch"]
        result = evaluate("joint", graph=graph)
        self.assertEqual(result["result"], "PASS", result["failures"])

    def test_merge_protocol_diagnostic_statuses_keeps_base_over_imu(self):
        key_value = types.SimpleNamespace
        status = types.SimpleNamespace
        statuses = [
            status(
                name="washbot_base_driver/protocol5.0",
                level=0,
                message="protocol5 link ready",
                values=[
                    key_value(key="protocol_version", value="5.0"),
                    key_value(key="transport_connected", value="true"),
                    key_value(key="session_ready", value="true"),
                    key_value(key="odometry_state", value="VALID"),
                    key_value(key="wheel_odom_valid", value="true"),
                    key_value(key="safety_state", value="0"),
                    key_value(key="status_flags", value="0x1"),
                    key_value(key="tx_frames", value="100"),
                    key_value(key="base_state_frames", value="100"),
                ],
            ),
            status(
                name="washbot_base_driver/protocol5/imu",
                level=0,
                message="imu available",
                values=[
                    key_value(key="availability", value="available"),
                    key_value(key="received_frames", value="996"),
                ],
            ),
        ]
        merged = protocol42.merge_protocol_diagnostic_statuses(statuses)
        self.assertIsNotNone(merged)
        assert merged is not None
        self.assertEqual(merged["protocol_version"], "5.0")
        self.assertEqual(merged["odometry_state"], "VALID")
        self.assertEqual(merged["availability"], "available")
        self.assertEqual(merged["_message"], "protocol5 link ready")


if __name__ == "__main__":
    unittest.main()
