#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

runtime_lib_dir="$PWD/.runtime/rdk_x5_dnn_1.24.5/lib"
if [[ -d "$runtime_lib_dir" ]]; then
  export LD_LIBRARY_PATH="$runtime_lib_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

python_bin="${WASHBOT_SIGHT_PYTHON:-python3}"
if [[ -z "${WASHBOT_SIGHT_PYTHON:-}" && -x "$HOME/.venvs/washbot_sight/bin/python" ]]; then
  python_bin="$HOME/.venvs/washbot_sight/bin/python"
fi

exec "$python_bin" run.py "$@"
