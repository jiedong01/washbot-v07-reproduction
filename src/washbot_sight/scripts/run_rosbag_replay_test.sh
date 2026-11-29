#!/usr/bin/env bash

set -eo pipefail

domain_id="${ROS_DOMAIN_ID:-120}"
if ! [[ "${domain_id}" =~ ^[0-9]+$ ]] \
    || [ "${domain_id}" -eq 0 ] \
    || [ "${domain_id}" -gt 232 ] \
    || [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: rosbag test requires isolated domain 1..232 and ROS_LOCALHOST_ONLY=1" >&2
    exit 2
fi

workspace="${WASHBOT_PERCEPTION_WORKSPACE:-/home/sunrise/ros2_ws}"
source /opt/ros/humble/setup.bash
source "${workspace}/install/setup.bash"
set -u

run_dir="$(mktemp -d /tmp/washbot_perception_bag.XXXXXX)"
bag="${run_dir}/polygon_tf_bag"
pids=()
cleanup() {
    status=$?
    if [ "${status}" -ne 0 ]; then
        for log in "${run_dir}"/*.log; do
            [ -f "${log}" ] && { echo "--- ${log}" >&2; tail -n 100 "${log}" >&2; }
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
        /tmp/washbot_perception_bag.*) rm -rf "${run_dir}" ;;
    esac
    return "${status}"
}
trap cleanup EXIT INT TERM

ros2 run washbot_sight create_synthetic_bag --output "${bag}"
ros2 bag info "${bag}"

setsid ros2 run washbot_sight polygon_tf_node --ros-args \
    -p use_sim_time:=true \
    -p input_topic:=/washbot/perception/test/vehicle_polygon_camera \
    -p output_topic:=/washbot/perception/test/vehicle_polygon_odom \
    -p target_frame:=odom \
    -p allow_latest_tf_fallback:=false \
    >"${run_dir}/polygon_tf.log" 2>&1 &
pids+=("$!")
setsid ros2 run washbot_sight output_probe --ros-args \
    -p topic:=/washbot/perception/test/vehicle_polygon_odom \
    -p expected_frame:=odom \
    -p expected_x:=2.5 \
    -p expected_y:=1.5 \
    -p timeout_sec:=15.0 \
    >"${run_dir}/probe.log" 2>&1 &
probe_pid="$!"
pids+=("${probe_pid}")

sleep 2
ros2 bag play "${bag}" --clock --rate 0.25 --disable-keyboard-controls
wait "${probe_pid}" || {
    cat "${run_dir}/probe.log" >&2
    cat "${run_dir}/polygon_tf.log" >&2
    exit 1
}
cat "${run_dir}/probe.log"
echo "PASS_ARM64: rosbag Polygon/TF replay used sim time and message stamp."
