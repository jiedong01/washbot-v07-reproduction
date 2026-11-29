#!/usr/bin/env bash

set -o pipefail

usage() {
    echo "usage: $0 BAG_DIRECTORY [--rviz]" >&2
}

if [ "$#" -lt 1 ] || [ "$#" -gt 2 ]; then
    usage
    exit 2
fi
bag="$1"
rviz=false
if [ "${2:-}" = "--rviz" ]; then
    rviz=true
elif [ -n "${2:-}" ]; then
    usage
    exit 2
fi

if ! [[ "${ROS_DOMAIN_ID:-}" =~ ^[0-9]+$ ]] \
    || [ "${ROS_DOMAIN_ID}" -eq 0 ] \
    || [ "${ROS_DOMAIN_ID}" -gt 232 ]; then
    echo "FAIL: replay requires isolated ROS_DOMAIN_ID 1..232" >&2
    exit 2
fi
if [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: replay requires ROS_LOCALHOST_ONLY=1" >&2
    exit 2
fi

if pgrep -f '/washbot_base_driver/base_driver_node([[:space:]]|$)' >/dev/null 2>&1 \
    || pgrep -f '/sllidar_ros2/sllidar_node([[:space:]]|$)' >/dev/null 2>&1; then
    echo "FAIL: a real base or lidar process exists; offline replay refused" >&2
    exit 2
fi

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
inspector="${script_dir}/inspect_bag_contract.py"
if [ ! -x "${inspector}" ]; then
    echo "FAIL: bag inspector is not executable: ${inspector}" >&2
    exit 2
fi

"${inspector}" "${bag}" || exit 2
ros2 bag info "${bag}" || exit 2
odom_source="$("${inspector}" "${bag}" --print-source)" || exit 2
replay_rate="${WASHBOT_REPLAY_RATE:-0.25}"
if ! python3 -c \
    'import sys; value=float(sys.argv[1]); assert value > 0.0' \
    "${replay_rate}" 2>/dev/null; then
    echo "FAIL: WASHBOT_REPLAY_RATE must be a positive number" >&2
    exit 2
fi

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
    use_sim_time:=true "rviz:=${rviz}" \
    >"${run_dir}/offline_mapping.log" 2>&1 &
launch_pid=$!
printf '%s\n' "${launch_pid}" > "${run_dir}/offline_mapping.pid"

sleep 3
if ! kill -0 "${launch_pid}" 2>/dev/null; then
    echo "FAIL: offline mapping launch exited" >&2
    tail -n 80 "${run_dir}/offline_mapping.log" >&2
    exit 1
fi

if [ "${odom_source}" = "/wheel/odom" ]; then
    bag_command=(
        ros2 bag play "${bag}" --clock --rate "${replay_rate}"
        --disable-keyboard-controls
        --topics /scan /wheel/odom
    )
else
    bag_command=(
        ros2 bag play "${bag}" --clock --rate "${replay_rate}"
        --disable-keyboard-controls
        --topics /scan /odom --remap /odom:=/wheel/odom
    )
fi
setsid "${bag_command[@]}" >"${run_dir}/offline_bag_play.log" 2>&1 &
bag_pid=$!
printf '%s\n' "${bag_pid}" > "${run_dir}/offline_bag_play.pid"

sleep 2
if ! kill -0 "${bag_pid}" 2>/dev/null; then
    echo "FAIL: rosbag playback exited" >&2
    tail -n 100 "${run_dir}/offline_bag_play.log" >&2
    exit 1
fi
if ! "${script_dir}/check_mapping_graph.py" --wait-topic /map \
    --wait-timeout 60; then
    echo "FAIL: replay did not produce /map" >&2
    tail -n 120 "${run_dir}/offline_bag_play.log" >&2
    tail -n 160 "${run_dir}/offline_mapping.log" >&2
    exit 1
fi
if ! "${script_dir}/check_mapping_stack.sh" --expect-scan --expect-odom \
    --expect-map --expect-complete-tf; then
    echo "FAIL: offline replay diagnostics failed" >&2
    tail -n 120 "${run_dir}/offline_mapping.log" >&2
    exit 1
fi

echo "OFFLINE REPLAY PASS"
