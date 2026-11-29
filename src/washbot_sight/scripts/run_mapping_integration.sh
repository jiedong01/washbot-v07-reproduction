#!/usr/bin/env bash

set -eo pipefail

domain_id="${ROS_DOMAIN_ID:-119}"
if ! [[ "${domain_id}" =~ ^[0-9]+$ ]] \
    || [ "${domain_id}" -eq 0 ] \
    || [ "${domain_id}" -gt 232 ] \
    || [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: Mapping integration requires isolated domain 1..232 and ROS_LOCALHOST_ONLY=1" >&2
    exit 2
fi

workspace="${WASHBOT_PERCEPTION_WORKSPACE:-/home/sunrise/ros2_ws}"
mapping_workspace="${WASHBOT_MAPPING_WORKSPACE:-/home/sunrise/ros2_ws}"
source /opt/ros/humble/setup.bash
source "${mapping_workspace}/install/setup.bash"
source "${workspace}/install/setup.bash"
set -u

run_dir="$(mktemp -d /tmp/washbot_perception_mapping.XXXXXX)"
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
        if [[ "${pid}" =~ ^[0-9]+$ ]]; then
            wait "${pid}" 2>/dev/null || true
        fi
    done
    case "${run_dir}" in
        /tmp/washbot_perception_mapping.*) rm -rf "${run_dir}" ;;
    esac
    return "${status}"
}
trap cleanup EXIT INT TERM

setsid ros2 launch washbot_bringup mapping_validation/offline_mapping.launch.py \
    use_sim_time:=false rviz:=false \
    >"${run_dir}/mapping.log" 2>&1 &
pids+=("$!")
setsid ros2 run washbot_bringup synthetic_mapping_fixture.py \
    >"${run_dir}/fixture.log" 2>&1 &
pids+=("$!")
setsid ros2 run washbot_sight polygon_tf_node --ros-args \
    -p input_topic:=/washbot/perception/test/vehicle_polygon_camera \
    -p output_topic:=/washbot/perception/test/vehicle_polygon_map \
    -p target_frame:=map \
    -p allow_latest_tf_fallback:=false \
    >"${run_dir}/polygon_tf.log" 2>&1 &
pids+=("$!")

sleep 4
ros2 run washbot_sight integration_probe --ros-args \
    -p mode:=mapping \
    -p input_topic:=/washbot/perception/test/vehicle_polygon_camera \
    -p output_topic:=/washbot/perception/test/vehicle_polygon_map \
    -p input_stamp_delay_sec:=3.0 \
    -p timeout_sec:=25.0

echo "PASS_ARM64: Mapping validation supplied map->odom and camera metric polygon reached map."
echo "PASS_OFFLINE: SIMULATED camera transform only; no real calibration claim."
