#!/usr/bin/env bash
# Bench helper: start rectangle localize node (optional) and run dual-mode debug CLI.
set -euo pipefail

MODE="${1:-rectangle}"
shift || true

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Prefer installed entry point when available.
if command -v ros2 >/dev/null 2>&1 \
    && ros2 pkg executables washbot_decision 2>/dev/null \
    | grep -Fq debug_wheel_stop_modes; then
    exec ros2 run washbot_decision debug_wheel_stop_modes --mode "${MODE}" "$@"
fi

export PYTHONPATH="${ROOT}:${PYTHONPATH:-}"
exec python3 -m washbot_decision.debug_wheel_stop_modes --mode "${MODE}" "$@"
