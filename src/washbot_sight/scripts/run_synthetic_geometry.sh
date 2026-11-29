#!/usr/bin/env bash

set -eo pipefail

domain_id="${ROS_DOMAIN_ID:-141}"
if ! [[ "${domain_id}" =~ ^[0-9]+$ ]] || [ "${domain_id}" -eq 0 ] \
    || [ "${domain_id}" -gt 232 ] || [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: synthetic geometry requires isolated ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1" >&2
    exit 2
fi
workspace="${WASHBOT_VISION_GEOMETRY_WORKSPACE:-/home/sunrise/ros2_ws}"
source /opt/ros/humble/setup.bash
source "${workspace}/install/setup.bash"
set -u
run_dir="$(mktemp -d /tmp/washbot_sight_geometry.XXXXXX)"
pids=()
cleanup() {
    status=$?
    if [ "${status}" -ne 0 ]; then
        for log in "${run_dir}"/*.log; do
            [ -f "${log}" ] && { echo "--- ${log}" >&2; tail -n 120 "${log}" >&2; }
        done
    fi
    for pid in "${pids[@]:-}"; do
        if [[ "${pid}" =~ ^[0-9]+$ ]] && kill -0 -- "-${pid}" 2>/dev/null; then
            kill -TERM -- "-${pid}" 2>/dev/null || true
        fi
    done
    for pid in "${pids[@]:-}"; do
        [[ "${pid}" =~ ^[0-9]+$ ]] && wait "${pid}" 2>/dev/null || true
    done
    case "${run_dir}" in /tmp/washbot_sight_geometry.*) rm -rf "${run_dir}" ;; esac
    return "${status}"
}
trap cleanup EXIT INT TERM

setsid ros2 launch washbot_sight synthetic_geometry.launch.py \
    >"${run_dir}/geometry.log" 2>&1 &
pids+=("$!")
sleep 2
ros2 run washbot_sight vision_geometry_probe --ros-args \
    -p mode:=geometry -p timeout_sec:=15.0
echo "PASS_SYNTHETIC: mask + aligned depth + CameraInfo -> metric camera Polygon."
