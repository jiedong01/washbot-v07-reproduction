#!/usr/bin/env python3
"""Private no-network allocator regression; process exit is not power loss."""
import os
from pathlib import Path
import select
import subprocess
import sys
import tempfile

native, helper, injection, parent, session_test, concurrency_test, concurrency_gate = map(Path, sys.argv[1:])
root = Path(tempfile.mkdtemp(prefix="p6-allocator-", dir=parent))
os.chmod(root, 0o700)

def run(args, *, env=None, expected=0):
    result = subprocess.run([str(helper), *map(str, args)], env=env, text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=10)
    if result.returncode != expected:
        raise AssertionError((args, expected, result.returncode, result.stdout, result.stderr))
    return result.stdout.strip()

def state(name):
    p = root / name
    p.mkdir(mode=0o700)
    run(["provision", p])
    assert run(["reserve", p, 7, 11]) == "1 8 0 11"
    return p

def child_env(call, nth, mode):
    env = dict(os.environ)
    env.update(LD_PRELOAD=str(injection), P6_ALLOC_FAULT_CALL=call,
               P6_ALLOC_FAULT_NTH=str(nth), P6_ALLOC_FAULT_MODE=mode)
    return env

native_result = subprocess.run([str(native), str(root / "native")], text=True,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=15)
assert native_result.returncode == 0, (native_result.stdout, native_result.stderr)
print(native_result.stdout.strip(), flush=True)

session_result = subprocess.run([str(session_test), str(root / "session")], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=15)
assert session_result.returncode == 0, (session_result.stdout, session_result.stderr)
print(session_result.stdout.strip(), flush=True)
concurrency_env = dict(os.environ, LD_PRELOAD=str(concurrency_gate))
concurrency_result = subprocess.run([str(concurrency_test), str(root / "concurrency")],
                                    env=concurrency_env, text=True, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE, timeout=25)
assert concurrency_result.returncode == 0, (concurrency_result.stdout, concurrency_result.stderr)
print(concurrency_result.stdout.strip(), flush=True)

# Restart after deliberate process exit at completed fsync/rename boundaries.
# No OPEN or handles have escaped from the interrupted call.
for call, nth, expected_seed in [
    ("fsync", 1, (8, 11)), ("fsync", 2, (13, 18)),
    ("fsync", 3, (13, 18)), ("fsync", 4, (13, 18)),
    ("renameat", 1, (13, 18)), ("renameat", 2, (13, 18)),
]:
    p = state(f"crash-{call}-{nth}")
    run(["reserve", p, 5, 7], env=child_env(call, nth, "crash_after"), expected=91)
    got = tuple(map(int, run(["reserve", p, 2, 3]).split()))
    assert got == (expected_seed[0], expected_seed[0] + 2,
                   expected_seed[1], expected_seed[1] + 3), (call, nth, got)

# Real syscall failures before durability boundaries must return no allocation.
for call, nth, expected_seed in [
    ("fsync", 1, (8, 11)), ("fsync", 2, (13, 18)),
    ("fsync", 3, (13, 18)), ("fsync", 4, (13, 18)),
    ("renameat", 1, (8, 11)), ("renameat", 2, (13, 18)),
]:
    p = state(f"error-{call}-{nth}")
    run(["reserve", p, 5, 7], env=child_env(call, nth, "error_before"), expected=42)
    got = tuple(map(int, run(["reserve", p, 2, 3]).split()))
    assert got == (expected_seed[0], expected_seed[0] + 2,
                   expected_seed[1], expected_seed[1] + 3), (call, nth, got)

# Simulate Linux close EIO only after the real temporary fd was closed and
# successfully fsynced. The injector terminates with 93 on a duplicate close.
def close_fault(args, nth, expected):
    result = subprocess.run([str(helper), *map(str, args)], env=child_env("close", nth, "error_after"),
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=10)
    assert result.returncode == expected, (args, result.returncode, result.stdout, result.stderr)
    assert "P6_TEST_CLOSE_EIO_AFTER_REAL_CLOSE" in result.stderr, result.stderr
    assert "P6_TEST_DOUBLE_CLOSE" not in result.stderr, result.stderr
    return result.stdout.strip()

for nth in (1, 2):
    p = root / f"close-provision-{nth}"
    p.mkdir(mode=0o700)
    close_fault(["provision", p], nth, 42)
    assert (p / "slot.0").exists() == (nth == 2)
    assert not (p / "slot.1").exists() and (p / f".slot.{nth - 1}.tmp").exists()
    run(["provision", p], expected=42)
    run(["reserve", p, 1, 1], expected=42)

p = state("close-reserve-first-slot")
old0, old1 = (p / "slot.0").read_bytes(), (p / "slot.1").read_bytes()
close_fault(["reserve", p, 5, 7], 1, 42)
assert (p / "slot.0").read_bytes() == old0 and (p / "slot.1").read_bytes() == old1
assert (p / ".slot.0.tmp").exists()
assert run(["reserve", p, 2, 3]) == "8 10 11 14"  # nothing was returned or committed

p = state("close-reserve-second-slot")
old0, old1 = (p / "slot.0").read_bytes(), (p / "slot.1").read_bytes()
close_fault(["reserve", p, 5, 7], 2, 42)
assert (p / "slot.0").read_bytes() != old0 and (p / "slot.1").read_bytes() == old1
assert (p / ".slot.1.tmp").exists()
assert run(["reserve", p, 2, 3]) == "13 15 18 21"  # higher committed slot wins

p = state("sticky-close-failure")
assert close_fault(["poison", p], 1, 0) == "poisoned"
assert run(["reserve", p, 1, 1]) == "8 9 11 12"
print("checked close EIO, no retry, provisioning and recovery passed", flush=True)

p = state("sticky-fsync-failure")
assert run(["poison", p], env=child_env("fsync", 1, "error_before")) == "poisoned"
assert run(["reserve", p, 1, 1]) == "8 9 11 12"

p = state("independent-processes")
holder = subprocess.Popen([str(helper), "hold", str(p)], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
try:
    ready, _, _ = select.select([holder.stdout], [], [], 10)
    assert ready and holder.stdout.readline().strip() == "locked", "holder did not acquire lock"
    run(["reserve", p, 1, 1], expected=42)
finally:
    if holder.poll() is None:
        holder.communicate(input="\n", timeout=10)
assert holder.returncode == 0, holder.returncode
assert run(["reserve", p, 1, 1]) == "8 9 11 12"
print("process locking, interrupted writes, and fsync/rename failures passed", flush=True)
print(f"test state: {root}", flush=True)
