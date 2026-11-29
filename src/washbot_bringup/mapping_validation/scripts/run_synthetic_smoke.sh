#!/usr/bin/env bash

set -o pipefail

if ! [[ "${ROS_DOMAIN_ID:-}" =~ ^[0-9]+$ ]] \
    || [ "${ROS_DOMAIN_ID}" -eq 0 ] \
    || [ "${ROS_DOMAIN_ID}" -gt 232 ]; then
    echo "FAIL: synthetic smoke requires isolated ROS_DOMAIN_ID 1..232" >&2
    exit 2
fi
if [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: synthetic smoke requires ROS_LOCALHOST_ONLY=1" >&2
    exit 2
fi
if pgrep -f '/washbot_base_driver/base_driver_node([[:space:]]|$)' >/dev/null 2>&1 \
    || pgrep -f '/sllidar_ros2/sllidar_node([[:space:]]|$)' >/dev/null 2>&1; then
    echo "FAIL: a real base or lidar process exists; synthetic smoke refused" >&2
    exit 2
fi

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
run_dir="${WASHBOT_MAPPING_RUN_DIR:-/tmp/washbot_mapping_validation_${USER}_${ROS_DOMAIN_ID}}"
case "${run_dir}" in
    /tmp/washbot_mapping_validation_*) ;;
    *) echo "FAIL: unsafe run directory: ${run_dir}" >&2; exit 2 ;;
esac
mkdir -p "${run_dir}"

cleanup() {
    "${script_dir}/cleanup_mapping_validation.sh" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

setsid ros2 launch washbot_bringup mapping_validation/offline_mapping.launch.py \
    use_sim_time:=false rviz:=false \
    >"${run_dir}/synthetic_mapping.log" 2>&1 &
launch_pid=$!
printf '%s\n' "${launch_pid}" > "${run_dir}/synthetic_mapping.pid"

sleep 3
if ! kill -0 "${launch_pid}" 2>/dev/null; then
    echo "FAIL: offline mapping launch exited" >&2
    tail -n 100 "${run_dir}/synthetic_mapping.log" >&2
    exit 1
fi

setsid ros2 run washbot_bringup synthetic_mapping_fixture.py \
    >"${run_dir}/synthetic_fixture.log" 2>&1 &
fixture_pid=$!
printf '%s\n' "${fixture_pid}" > "${run_dir}/synthetic_fixture.pid"

if ! "${script_dir}/check_mapping_graph.py" --wait-topic /map \
    --wait-timeout 30; then
    echo "FAIL: synthetic stack did not produce /map" >&2
    tail -n 100 "${run_dir}/synthetic_fixture.log" >&2
    tail -n 160 "${run_dir}/synthetic_mapping.log" >&2
    exit 1
fi

"${script_dir}/check_mapping_stack.sh" --expect-scan --expect-odom \
    --expect-map --expect-complete-tf || {
    tail -n 160 "${run_dir}/synthetic_mapping.log" >&2
    exit 1
}

echo "PASS_OFFLINE: synthetic LaserScan/wheel odom produced map and complete TF"
