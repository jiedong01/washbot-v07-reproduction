#!/usr/bin/env bash
# Compatibility wrapper: odom trust live test now lives in washbot_mapping.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
exec bash "${ROOT}/src/washbot_mapping/tools/run_odom_trust_live.sh" "$@"
