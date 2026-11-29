#!/usr/bin/env bash
# Compatibility wrapper: odom trust tools now live in washbot_mapping.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
exec bash "${ROOT}/src/washbot_mapping/tools/record_odom_manual_traj.sh" "$@"
