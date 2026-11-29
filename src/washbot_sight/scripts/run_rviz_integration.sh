#!/usr/bin/env bash

set -eo pipefail

domain_id="${ROS_DOMAIN_ID:-121}"
if ! [[ "${domain_id}" =~ ^[0-9]+$ ]] \
    || [ "${domain_id}" -eq 0 ] \
    || [ "${domain_id}" -gt 232 ] \
    || [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: RViz integration requires isolated domain and ROS_LOCALHOST_ONLY=1" >&2
    exit 2
fi

workspace="${WASHBOT_PERCEPTION_WORKSPACE:-/home/sunrise/ros2_ws}"
planner_workspace="${WASHBOT_PLANNER_WORKSPACE:-/home/sunrise/ros2_ws}"
source /opt/ros/humble/setup.bash
source "${planner_workspace}/install/setup.bash"
source "${workspace}/install/setup.bash"
set -u

run_dir="$(mktemp -d /tmp/washbot_perception_rviz.XXXXXX)"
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
        if [[ "${pid}" =~ ^[0-9]+$ ]]; then wait "${pid}" 2>/dev/null || true; fi
    done
    case "${run_dir}" in
        /tmp/washbot_perception_rviz.*) rm -rf "${run_dir}" ;;
    esac
    return "${status}"
}
trap cleanup EXIT INT TERM

setsid ros2 run washbot_sight visualization_fixture \
    >"${run_dir}/fixture.log" 2>&1 &
pids+=("$!")

for target in base_link odom map; do
    setsid ros2 run washbot_sight polygon_tf_node --ros-args \
        -r __node:=polygon_tf_${target} \
        -p input_topic:=/washbot/perception/test/vehicle_polygon_camera \
        -p output_topic:=/washbot/perception/test/vehicle_polygon_${target} \
        -p marker_topic:=/washbot/perception/test/markers_${target%%_link} \
        -p status_topic:=/washbot/perception/test/status_${target} \
        -p target_frame:=${target} \
        -p allow_latest_tf_fallback:=false \
        >"${run_dir}/polygon_tf_${target}.log" 2>&1 &
    pids+=("$!")
done

setsid ros2 run washbot_decision planner_node --ros-args \
    -p frame_id:=odom \
    -p polygon_topic:=/washbot/perception/test/vehicle_polygon_odom \
    >"${run_dir}/planner.log" 2>&1 &
pids+=("$!")

share="${workspace}/install/washbot_sight/share/washbot_sight"
setsid rviz2 -d "${share}/rviz/perception_integration.rviz" \
    >"${run_dir}/rviz.log" 2>&1 &
rviz_pid="$!"
pids+=("${rviz_pid}")

duration="${WASHBOT_RVIZ_TEST_DURATION:-15}"
sleep "${duration}"
if ! kill -0 "${rviz_pid}" 2>/dev/null; then
    cat "${run_dir}/rviz.log" >&2
    exit 1
fi
if grep -Ei "PluginlibFactory.*error|Segmentation fault|fatal" \
    "${run_dir}/rviz.log" >/dev/null; then
    cat "${run_dir}/rviz.log" >&2
    exit 1
fi
echo "PASS_ARM64: RViz loaded TF, camera/base/odom/map markers and Planner Path for ${duration}s."
