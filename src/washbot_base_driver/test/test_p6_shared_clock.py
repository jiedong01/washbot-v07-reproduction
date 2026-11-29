#!/usr/bin/env python3
"""Check Python monotonic_ns and Linux CLOCK_MONOTONIC in a C++ process."""
import subprocess
import sys
import time

probe = sys.argv[1]
for attempt in range(20):
    lower = time.monotonic_ns()
    out = subprocess.check_output([probe, "--clock"], text=True)
    upper = time.monotonic_ns()
    observed = int(out.strip())
    if not lower <= observed <= upper:
        raise AssertionError(
            f"iteration {attempt}: {lower} <= {observed} <= {upper} failed"
        )
print("CLOCK_MONOTONIC_CPP_PYTHON_BRACKETED=20")
