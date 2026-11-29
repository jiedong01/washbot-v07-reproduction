"""Startup must fail closed for absent/corrupt/interrupted allocator state."""
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from tools.washbot_sim.isolation.p6_ros_isolation import remap_args

candidate, root = sys.argv[1:]
base = Path(tempfile.mkdtemp(prefix="provision_startup_", dir=root))
def fresh(name):
    d = base / name
    d.mkdir(mode=0o700)
    return d
def snapshot(d):
    return sorted((p.name, p.stat().st_mode & 0o777, hashlib.sha256(p.read_bytes()).hexdigest())
                  for p in d.iterdir() if p.is_file())
def provision(d):
    return subprocess.run([candidate, "--p6-provision", str(d)], capture_output=True, text=True, timeout=8)
def start(d):
    return subprocess.run([candidate, "--ros-args", "-p", "state_dir:=" + str(d),
        "-p", "local_ip:=127.0.0.1", "-p", "local_port:=32002",
        "-p", "mcu_ip:=127.0.0.2", "-p", "mcu_port:=32001", *remap_args()],
        capture_output=True, text=True, timeout=8)

good = fresh("good")
assert provision(good).returncode == 0
saved = snapshot(good)
again = provision(good)
assert again.returncode != 0 and snapshot(good) == saved, "repeat provision changed existing state"
missing = fresh("missing")
partial = fresh("partial")
shutil.copyfile(good / "slot.0", partial / "slot.0")
os.chmod(partial / "slot.0", 0o600)
corrupt = fresh("corrupt")
assert provision(corrupt).returncode == 0
with (corrupt / "slot.0").open("r+b") as f:
    first = f.read(1); f.seek(0); f.write(bytes([first[0] ^ 0x80]))
bad_mode = fresh("bad_mode"); os.chmod(bad_mode, 0o755)
for d in (missing, partial, corrupt, bad_mode):
    before = snapshot(d)
    result = start(d)
    after = snapshot(d)
    assert result.returncode != 0 and before == after, (d.name, result.returncode, result.stderr)
    message = result.stderr.lower()
    assert "allocator" in message and "do not" in message, (d.name, message)
    print("PROVISION_STARTUP_PASS", d.name, "exit=", result.returncode,
          "diagnostic=", " ".join(result.stderr.split())[:500])
print("PROVISION_REPEAT_REFUSED state_unchanged=YES")
