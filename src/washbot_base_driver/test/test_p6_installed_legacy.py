"""Exercise the installed legacy entrypoint policy and safe offline paths.

Run under the phase-1 network/device isolation wrapper. The fake evidence
below is input to an offline report combiner, not evidence of real operation.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

installed = Path(sys.argv[1])
tests = Path(sys.argv[2])
case_dir = Path(tempfile.mkdtemp(prefix="installed_legacy_", dir=sys.argv[3]))
env = os.environ.copy()
env["TMPDIR"] = str(case_dir)
env["PYTHONPATH"] = str(installed) + os.pathsep + env.get("PYTHONPATH", "")

def run(args, expected=0):
    result = subprocess.run([str(x) for x in args], text=True, capture_output=True,
                            env=env, timeout=60)
    assert result.returncode == expected, (args, result.returncode, result.stdout, result.stderr)
    return result

for name in ("protocol41_bench_motion", "protocol41_keyboard_teleop",
             "simple_chassis_teleop", "simple_chassis_straight_traj",
             "protocol43b_fake_probe", "test_protocol5_loopback"):
    result = run([installed / name, "--help"], 2)
    assert "disabled" in result.stderr.lower(), (name, result.stderr)
    print("INSTALLED_BLOCKED_PASS", name, "exit=2")

result = run([sys.executable, tests / "test_p6_legacy_cli_guards.py", installed])
assert "LEGACY_GUARD_BEHAVIOR_PASS" in result.stdout
print(result.stdout.strip())
run([installed / "protocol5_imu_covariance_calibration", "--self-test"])
run([installed / "protocol44_network_fault_proxy", "--self-test"])
print("INSTALLED_OFFLINE_SELF_TESTS_PASS")

fake_probe = case_dir / "fake_probe.json"
run([installed / "protocol44_fake_probe", "--software-git-sha", "0" * 40,
     "--software-worktree-dirty", "true", "--ros-domain-id", "178", "--output", fake_probe])
probe_result = json.loads(fake_probe.read_text())
assert probe_result["result"] == "PASS", probe_result

fake = {"runtime": {"simulated_reboots": 1}, "protocol5": {
    "device_info_sent": 2, "system_state_sent": 20, "imu_state_sent": 100,
    "bad_crc_sent": 1, "bad_length_sent": 1, "semantic_invalid_sent": 1,
    "disconnect_windows": 1, "mode_commands_accepted": 1,
    "camera_commands_accepted": 1, "observed_command_sessions": [1, 2, 3]}}
host = {"result": "PASS"}
for name, data in (("fake.json", fake), ("host.json", host)):
    (case_dir / name).write_text(json.dumps(data))
report = case_dir / "accept.json"
run([installed / "protocol5_loopback", "accept", "--fake", case_dir / "fake.json",
     "--host", case_dir / "host.json", "--output", report])
assert json.loads(report.read_text())["result"] == "PASS"
assert (installed / "tf_edge_probe").is_file()
print("INSTALLED_OFFLINE_REPORTS_PASS fixture_only=true")
print("INSTALLED_READONLY_ENTRYPOINT_PRESENT tf_edge_probe=true")
