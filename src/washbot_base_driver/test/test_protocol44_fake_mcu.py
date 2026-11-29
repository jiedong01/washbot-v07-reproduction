#!/usr/bin/env python3

import importlib.util
import json
import pathlib
import struct
import sys
import tempfile
import types
import unittest


TOOLS = pathlib.Path(__file__).resolve().parents[1] / "tools"
SCHEMA = pathlib.Path(__file__).resolve().parent / "data/protocol44_step31_acceptance_schema.json"
GIT_SHA = "90456798d9ee064b2c2db2bcff8fe288ce77c7f6"


def load_tool(name):
    path = TOOLS / f"{name}.py"
    spec = importlib.util.spec_from_file_location(f"test_{name}", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


probe = load_tool("protocol44_fake_probe")
proxy = load_tool("protocol44_network_fault_proxy")
maintenance = load_tool("protocol44_maintenance_check")
acceptance = load_tool("protocol44_acceptance_check")


class Protocol44FakeMcuTests(unittest.TestCase):
    def test_all_fake_fault_scenarios_pass_with_unique_reasons(self):
        scenarios = probe.run_scenarios()
        failures = {
            name: item
            for name, item in scenarios.items()
            if item.get("result") != "PASS"
        }
        self.assertEqual(failures, {})
        reasons = [item["reason"] for item in scenarios.values()]
        self.assertEqual(len(reasons), len(set(reasons)))

    def test_requirement_matrix_has_an_automated_test_per_row(self):
        self.assertEqual(
            set(probe.REQUIREMENT_COVERAGE),
            set(acceptance.REQUIRED_COVERAGE),
        )
        for tests in probe.REQUIREMENT_COVERAGE.values():
            self.assertTrue(tests)
            self.assertTrue(all(isinstance(item, str) and item for item in tests))

    def test_retired_session_and_hard_timeout_are_fail_closed(self):
        controller = probe.make_controller()
        probe.establish(controller, session=0x1111)
        controller.handle_frame(
            probe.command(0x1111, 2, probe.FAKE.MODE_VELOCITY, 100),
            0.01,
        )
        controller.check_command_watchdog(0.52)
        self.assertTrue(controller.hard_timeout_active)
        self.assertEqual(controller.actual_vx_m_s, 0.0)
        controller.handle_frame(probe.command(0x2222, 10), 0.53)
        controller.handle_frame(
            probe.command(0x1111, 3, probe.FAKE.MODE_VELOCITY, 100),
            0.54,
        )
        self.assertEqual(controller.session_id, 0x2222)
        self.assertIn(0x1111, controller.retired_sessions)
        self.assertEqual(controller.actual_vx_m_s, 0.0)

    def test_network_fault_engine_covers_loss_delay_duplicate_reorder_and_corruption(self):
        packet = proxy.encode_test_cmd()
        engine = proxy.FaultEngine(
            proxy.FaultConfig(
                delay_ms=10,
                duplicate_every=1,
                corrupt_crc_every=1,
                wrong_session_every=1,
            )
        )
        output = engine.process("host_to_lower", packet, 1.0)
        self.assertEqual(len(output), 2)
        self.assertGreaterEqual(output[0].due, 1.01)
        self.assertFalse(proxy.valid_protocol_frame(output[0].data))
        self.assertNotEqual(output[0].data[8:10], packet[8:10])

        reorder = proxy.FaultEngine(proxy.FaultConfig(reorder_every=2))
        observed = []
        for sequence in (1, 2, 3):
            observed.extend(
                reorder.process(
                    "host_to_lower", proxy.encode_test_cmd(sequence), float(sequence)
                )
            )
        self.assertEqual(
            [struct.unpack_from("<H", item.data, 4)[0] for item in observed],
            [1, 3, 2],
        )

    def test_proxy_rejects_non_loopback_without_explicit_isolated_scope(self):
        parser = proxy.build_parser()
        args = parser.parse_args(["--host-target-ip", "192.0.2.10"])
        with self.assertRaises(SystemExit):
            proxy.validate_scope(args, parser)

    def test_source_hash_paths_support_extensionless_install_names(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            installed = root / "fake_mcu_protocol4"
            installed.write_text("installed tool\n", encoding="utf-8")
            self.assertEqual(
                probe.resolve_tool_path(root, "fake_mcu_protocol4.py"),
                installed,
            )
            self.assertEqual(
                acceptance.resolve_tool_path(root, "fake_mcu_protocol4.py"),
                installed,
            )

    def test_evidence_chain_and_pcap_hash_validate(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            fake_path = root / "fake.json"
            proxy_path = root / "proxy.json"
            pcap_path = root / "faults.pcap"
            maintenance_path = root / "maintenance.json"

            fake_args = types.SimpleNamespace(
                software_git_sha=GIT_SHA,
                software_worktree_dirty="true",
                ros_domain_id=148,
            )
            fake_report = probe.build_report(fake_args)
            fake_path.write_text(
                json.dumps(fake_report, indent=2, sort_keys=True) + "\n",
                encoding="utf-8",
            )

            proxy_args = types.SimpleNamespace(
                software_git_sha=GIT_SHA,
                software_worktree_dirty="true",
                pcap=pcap_path,
                output=proxy_path,
            )
            self.assertEqual(proxy.self_test(proxy_args), 0)

            maintenance_report = maintenance.validate(fake_path)
            maintenance_path.write_text(
                json.dumps(maintenance_report, indent=2, sort_keys=True) + "\n",
                encoding="utf-8",
            )
            report = acceptance.validate(
                fake_path,
                proxy_path,
                maintenance_path,
                SCHEMA,
            )
            self.assertEqual(report["result"], "PASS", report["failures"])
            self.assertEqual(report["scenario_summary"]["failed"], 0)
            self.assertTrue(report["pcap"]["present"])

    def test_acceptance_counts_each_failed_scenario(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            fake_path = root / "fake.json"
            proxy_path = root / "proxy.json"
            pcap_path = root / "faults.pcap"
            maintenance_path = root / "maintenance.json"

            fake_args = types.SimpleNamespace(
                software_git_sha=GIT_SHA,
                software_worktree_dirty="true",
                ros_domain_id=148,
            )
            fake_report = probe.build_report(fake_args)
            fake_path.write_text(json.dumps(fake_report), encoding="utf-8")
            maintenance_report = maintenance.validate(fake_path)
            maintenance_path.write_text(
                json.dumps(maintenance_report), encoding="utf-8"
            )

            proxy_args = types.SimpleNamespace(
                software_git_sha=GIT_SHA,
                software_worktree_dirty="true",
                pcap=pcap_path,
                output=proxy_path,
            )
            self.assertEqual(proxy.self_test(proxy_args), 0)

            fake_report["scenarios"]["crc_error"]["result"] = "FAIL"
            fake_report["content_sha256"] = acceptance.content_hash(fake_report)
            fake_path.write_text(json.dumps(fake_report), encoding="utf-8")
            proxy_report = json.loads(proxy_path.read_text(encoding="utf-8"))
            proxy_report["scenarios"]["packet_loss"]["pass"] = False
            proxy_report["content_sha256"] = acceptance.content_hash(proxy_report)
            proxy_path.write_text(json.dumps(proxy_report), encoding="utf-8")

            report = acceptance.validate(
                fake_path,
                proxy_path,
                maintenance_path,
                SCHEMA,
            )
            self.assertEqual(report["result"], "FAIL")
            self.assertEqual(report["scenario_summary"]["passed"], 24)
            self.assertEqual(report["scenario_summary"]["failed"], 2)

    def test_content_hash_detects_tampering(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = pathlib.Path(temporary) / "fake.json"
            args = types.SimpleNamespace(
                software_git_sha=GIT_SHA,
                software_worktree_dirty="true",
                ros_domain_id=148,
            )
            report = probe.build_report(args)
            report["parameters"]["valid_ms"] = 101
            path.write_text(json.dumps(report), encoding="utf-8")
            result = maintenance.validate(path)
            self.assertEqual(result["result"], "FAIL")
            self.assertIn("fake probe content_sha256 mismatch", result["failures"])


if __name__ == "__main__":
    unittest.main()
