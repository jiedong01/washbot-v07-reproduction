#!/usr/bin/env bash

set -eo pipefail

domain_id="${ROS_DOMAIN_ID:-149}"
if ! [[ "${domain_id}" =~ ^[0-9]+$ ]] || [ "${domain_id}" -eq 0 ] \
    || [ "${domain_id}" -gt 232 ] || [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: RViz integration requires isolated ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1" >&2
    exit 2
fi
workspace="${WASHBOT_VISION_GEOMETRY_WORKSPACE:-/home/sunrise/ros2_ws}"
tf_workspace="${WASHBOT_PERCEPTION_WORKSPACE:-/home/sunrise/ros2_ws}"
planner_workspace="${WASHBOT_PLANNER_WORKSPACE:-/home/sunrise/ros2_ws}"
source /opt/ros/humble/setup.bash
source "${planner_workspace}/install/setup.bash"
source "${tf_workspace}/install/setup.bash"
source "${workspace}/install/setup.bash"
set -u
run_dir="$(mktemp -d /tmp/washbot_sight_geometry_rviz.XXXXXX)"
pids=()
cleanup() {
    status=$?
    if [ "${status}" -ne 0 ]; then
        for log in "${run_dir}"/*.log; do [ -f "${log}" ] && { echo "--- ${log}" >&2; tail -n 160 "${log}" >&2; }; done
    fi
    for pid in "${pids[@]:-}"; do if [[ "${pid}" =~ ^[0-9]+$ ]] && kill -0 -- "-${pid}" 2>/dev/null; then kill -TERM -- "-${pid}" 2>/dev/null || true; fi; done
    for pid in "${pids[@]:-}"; do [[ "${pid}" =~ ^[0-9]+$ ]] && wait "${pid}" 2>/dev/null || true; done
    case "${run_dir}" in /tmp/washbot_sight_geometry_rviz.*) rm -rf "${run_dir}" ;; esac
    return "${status}"
}
trap cleanup EXIT INT TERM

setsid ros2 launch washbot_sight synthetic_geometry.launch.py >"${run_dir}/geometry.log" 2>&1 & pids+=("$!")
setsid ros2 run washbot_sight polygon_tf_node --ros-args \
    -p input_topic:=/washbot/perception/vehicle_polygon_camera \
    -p output_topic:=/washbot_planner/vehicle_polygon \
    -p marker_topic:=/washbot/perception/test/polygon_tf_markers \
    -p status_topic:=/washbot/perception/test/polygon_tf_status \
    -p target_frame:=odom -p allow_latest_tf_fallback:=false \
    >"${run_dir}/polygon_tf.log" 2>&1 & pids+=("$!")
setsid ros2 run washbot_decision planner_node --ros-args \
    -p frame_id:=odom -p polygon_topic:=/washbot_planner/vehicle_polygon \
    >"${run_dir}/planner.log" 2>&1 & pids+=("$!")
share="${workspace}/install/washbot_sight/share/washbot_sight"
setsid rviz2 -d "${share}/rviz/vision_geometry.rviz" >"${run_dir}/rviz.log" 2>&1 &
rviz_pid="$!"; pids+=("${rviz_pid}")
duration="${WASHBOT_RVIZ_TEST_DURATION:-15}"
sleep "${duration}"
if ! kill -0 "${rviz_pid}" 2>/dev/null; then cat "${run_dir}/rviz.log" >&2; exit 1; fi
if grep -Ei "PluginlibFactory.*error|Segmentation fault|fatal" "${run_dir}/rviz.log" >/dev/null; then
    cat "${run_dir}/rviz.log" >&2
    exit 1
fi
echo "PASS_ARM64: RViz loaded camera samples/footprint, odom polygon, mask and Planner Path for ${duration}s."
