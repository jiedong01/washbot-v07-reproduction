#!/usr/bin/env bash

set -eo pipefail

domain_id="${ROS_DOMAIN_ID:-143}"
if ! [[ "${domain_id}" =~ ^[0-9]+$ ]] || [ "${domain_id}" -eq 0 ] \
    || [ "${domain_id}" -gt 232 ] || [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: Planner E2E requires isolated ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1" >&2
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
run_dir="$(mktemp -d /tmp/washbot_sight_geometry_planner.XXXXXX)"
pids=()
cleanup() {
    status=$?
    if [ "${status}" -ne 0 ]; then
        for log in "${run_dir}"/*.log; do [ -f "${log}" ] && { echo "--- ${log}" >&2; tail -n 140 "${log}" >&2; }; done
    fi
    for pid in "${pids[@]:-}"; do if [[ "${pid}" =~ ^[0-9]+$ ]] && kill -0 -- "-${pid}" 2>/dev/null; then kill -TERM -- "-${pid}" 2>/dev/null || true; fi; done
    for pid in "${pids[@]:-}"; do [[ "${pid}" =~ ^[0-9]+$ ]] && wait "${pid}" 2>/dev/null || true; done
    case "${run_dir}" in /tmp/washbot_sight_geometry_planner.*) rm -rf "${run_dir}" ;; esac
    return "${status}"
}
trap cleanup EXIT INT TERM

setsid ros2 launch washbot_sight synthetic_geometry.launch.py >"${run_dir}/geometry.log" 2>&1 &
pids+=("$!")
setsid ros2 run washbot_sight polygon_tf_node --ros-args \
    -p input_topic:=/washbot/perception/vehicle_polygon_camera \
    -p output_topic:=/washbot_planner/vehicle_polygon \
    -p marker_topic:=/washbot/perception/test/polygon_tf_markers \
    -p status_topic:=/washbot/perception/test/polygon_tf_status \
    -p target_frame:=odom -p allow_latest_tf_fallback:=false \
    >"${run_dir}/polygon_tf.log" 2>&1 &
pids+=("$!")
setsid ros2 run washbot_decision planner_node --ros-args \
    -p frame_id:=odom -p polygon_topic:=/washbot_planner/vehicle_polygon \
    >"${run_dir}/planner.log" 2>&1 &
pids+=("$!")
sleep 3
ros2 run washbot_sight vision_geometry_probe --ros-args \
    -p mode:=planner \
    -p odom_polygon_topic:=/washbot_planner/vehicle_polygon \
    -p timeout_sec:=20.0
echo "PASS_ARM64: planning-only full synthetic chain; no FollowPath or motion node started."
