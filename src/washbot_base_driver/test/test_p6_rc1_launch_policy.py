#!/usr/bin/env python3
"""Behavioral regression for the production launch protocol gate."""
import importlib.util
from pathlib import Path
import unittest

LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "base_driver.launch.py"
spec = importlib.util.spec_from_file_location("washbot_base_launch_under_test", LAUNCH)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class LaunchPolicy(unittest.TestCase):
    def test_only_rc1_can_resolve(self):
        for version in ("4.0", "4.1", "4.2", "4.3", "4.4", "5.0", "6.0", ""):
            with self.subTest(version=version):
                with self.assertRaises(RuntimeError):
                    module.resolve_base_configuration("/share", "auto", version)

    def test_rc1_uses_explicit_rc1_configuration(self):
        result = module.resolve_base_configuration("/share", "auto", "6.0-rc1")
        self.assertEqual(result, "/share/config/base_driver_protocol6_rc1.yaml")

    def test_legacy_configuration_rejected(self):
        for name in ("development", "protocol44", "protocol5", "protocol6"):
            with self.subTest(configuration=name):
                with self.assertRaises(RuntimeError):
                    module.resolve_base_configuration("/share", name, "6.0-rc1")


if __name__ == "__main__":
    unittest.main(verbosity=2)
