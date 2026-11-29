#!/usr/bin/env bash
# One-shot manual odom trajectory recorder.
# Start this script -> stack up + recording; press q -> save + teardown.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
# ROS setup.bash references optional unset vars; keep nounset off while sourcing.
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${ROOT}/install/setup.bash"
set -u
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
exec python3 "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/record_odom_manual_traj.py" "$@"
