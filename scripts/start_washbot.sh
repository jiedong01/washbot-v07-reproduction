#!/usr/bin/env bash
set -eo pipefail

readonly WASHBOT_WORKSPACE=/home/sunrise/ros2_ws
readonly WASHBOT_PROFILE="${WASHBOT_STARTUP_PROFILE:-safe_product_layer}"

if [[ "$(id -u)" -eq 0 ]]; then
  echo "washbot startup must run as the sunrise user" >&2
  exit 77
fi

source /opt/ros/humble/setup.bash
source "${WASHBOT_WORKSPACE}/install/setup.bash"
set -u

cd "${WASHBOT_WORKSPACE}"

case "${WASHBOT_PROFILE}" in
  safe_product_layer)
    exec ros2 launch washbot_bringup washbot_product_layer.launch.py \
      plan_only:=true \
      start_api:=true
    ;;
  *)
    echo "unsupported WASHBOT_STARTUP_PROFILE: ${WASHBOT_PROFILE}" >&2
    echo "motion-capable startup requires a separately reviewed profile" >&2
    exit 64
    ;;
esac
