#!/usr/bin/env bash
# Actual menu/P6 owner/independent peer; always inside the isolated launcher.
set -euo pipefail
umask 077
WASHBOT_WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd -P)"
if [[ $# -ne 2 || ! -d "$1" || -L "$1" ]]; then
    printf 'Usage: %s EXISTING_TASK_DIR {normal|disconnect|fault|auto}\n' "$0" >&2; exit 2
fi
WASHBOT_ARTIFACTS="$(cd -- "$1" && pwd -P)"
case "$WASHBOT_ARTIFACTS/" in
    "$WASHBOT_WORKSPACE"/codex_product/*/) ;;
    *) printf 'Refusing: task directory must be under workspace codex_product\n' >&2; exit 2 ;;
esac
case "$2" in normal|disconnect|fault|auto) WASHBOT_MODE="$2" ;; *) echo 'Unknown mode' >&2; exit 2 ;; esac
WASHBOT_PREFIX="$(python3 -c 'from ament_index_python.packages import get_package_prefix; print(get_package_prefix("washbot_base_driver"))')"
WASHBOT_PREFIX="$(cd -- "$WASHBOT_PREFIX" && pwd -P)"
case "$WASHBOT_PREFIX/" in
    "$WASHBOT_WORKSPACE"/install_v2/*/) ;;
    "$WASHBOT_WORKSPACE"/install_v2/) ;;
    *) echo 'Refusing: source this workspace install_v2 before running' >&2; exit 2 ;;
esac
WASHBOT_CASE="$(mktemp -d "$WASHBOT_ARTIFACTS/manual_${WASHBOT_MODE}_XXXXXX")"
WASHBOT_WRAPPER="$WASHBOT_WORKSPACE/tools/washbot_sim/isolation/run_isolated.sh"
WASHBOT_TEST="$WASHBOT_WORKSPACE/src/washbot_debug_control/test/manual_p6_menu_peer.py"
if [[ "$WASHBOT_MODE" != auto ]]; then
    exec "$WASHBOT_WRAPPER" --artifacts "$WASHBOT_ARTIFACTS" -- python3 "$WASHBOT_TEST" "$WASHBOT_WORKSPACE" "$WASHBOT_CASE" "$WASHBOT_MODE"
fi
WASHBOT_SIM_AUTO_STATE="$WASHBOT_CASE/owner_state"
mkdir -m 700 "$WASHBOT_SIM_AUTO_STATE"
export WASHBOT_SIM_AUTO_STATE
WASHBOT_MANUAL_CONFIG="$WASHBOT_CASE/manual_sim.yaml"
python3 - "$WASHBOT_MANUAL_CONFIG" "$WASHBOT_SIM_AUTO_STATE" <<'PYCONFIG'
import json,sys
from pathlib import Path
Path(sys.argv[1]).write_text('version: 1\nrenewal_interval_ms: 100\ndisconnect_timeout_ms: 300\nstop_timeout_s: 2.0\nweb_port: 0\nowner_state_dir: '+json.dumps(sys.argv[2])+'\n')
PYCONFIG
WASHBOT_DRIVER_SRC="$WASHBOT_WORKSPACE/src/washbot_base_driver/config/base_driver_protocol6_rc1.yaml"
WASHBOT_DRIVER_INST="$WASHBOT_PREFIX/share/washbot_base_driver/config/base_driver_protocol6_rc1.yaml"
WASHBOT_DEBUG_PREFIX="$(python3 -c 'from ament_index_python.packages import get_package_prefix; print(get_package_prefix("washbot_debug_control"))')"
WASHBOT_DEBUG_PREFIX="$(cd -- "$WASHBOT_DEBUG_PREFIX" && pwd -P)"
case "$WASHBOT_DEBUG_PREFIX/" in
    "$WASHBOT_WORKSPACE"/install_v2/*/) ;;
    "$WASHBOT_WORKSPACE"/install_v2/) ;;
    *) echo 'Refusing: debug control is not from this workspace install_v2' >&2; exit 2 ;;
esac
WASHBOT_MANUAL_SRC="$WASHBOT_WORKSPACE/src/washbot_debug_control/config/manual_p6.yaml"
WASHBOT_MANUAL_INST="$WASHBOT_DEBUG_PREFIX/share/washbot_debug_control/config/manual_p6.yaml"
sha256sum "$WASHBOT_DRIVER_SRC" "$WASHBOT_DRIVER_INST" "$WASHBOT_MANUAL_SRC" "$WASHBOT_MANUAL_INST" > "$WASHBOT_CASE/config_before.sha256"
set +e
"$WASHBOT_WRAPPER" --artifacts "$WASHBOT_ARTIFACTS" -- bash -c '
set -euo pipefail
sim_config="$1"; manual_config="$2"; driver_src="$3"; driver_inst="$4"; manual_src="$5"; manual_inst="$6"; test_file="$7"; workspace="$8"; case_dir="$9"
mount --bind "$sim_config" "$driver_src"
mount --bind "$sim_config" "$driver_inst"
mount --bind "$manual_config" "$manual_src"
mount --bind "$manual_config" "$manual_inst"
cmp "$driver_src" "$driver_inst"
cmp "$manual_src" "$manual_inst"
exec python3 "$test_file" "$workspace" "$case_dir" auto
' washbot-auto "$WASHBOT_WORKSPACE/tools/washbot_sim/config/base_driver_sim.yaml" "$WASHBOT_MANUAL_CONFIG" "$WASHBOT_DRIVER_SRC" "$WASHBOT_DRIVER_INST" "$WASHBOT_MANUAL_SRC" "$WASHBOT_MANUAL_INST" "$WASHBOT_TEST" "$WASHBOT_WORKSPACE" "$WASHBOT_CASE"
WASHBOT_RESULT=$?
set -e
sha256sum "$WASHBOT_DRIVER_SRC" "$WASHBOT_DRIVER_INST" "$WASHBOT_MANUAL_SRC" "$WASHBOT_MANUAL_INST" > "$WASHBOT_CASE/config_after.sha256"
if ! cmp -s "$WASHBOT_CASE/config_before.sha256" "$WASHBOT_CASE/config_after.sha256"; then
    echo 'FAIL: real configuration changed during isolated test' >&2; exit 1
fi
printf 'CONFIG_UNCHANGED and evidence=%s\n' "$WASHBOT_CASE"
exit "$WASHBOT_RESULT"
