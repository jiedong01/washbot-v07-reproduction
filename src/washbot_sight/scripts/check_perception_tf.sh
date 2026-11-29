#!/usr/bin/env bash

set -euo pipefail

domain_id="${ROS_DOMAIN_ID:-0}"
if ! [[ "${domain_id}" =~ ^[0-9]+$ ]] \
    || [ "${domain_id}" -eq 0 ] \
    || [ "${domain_id}" -gt 232 ] \
    || [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: diagnostics require isolated ROS_DOMAIN_ID 1..232 and ROS_LOCALHOST_ONLY=1" >&2
    exit 2
fi

input_topic="${WASHBOT_POLYGON_INPUT_TOPIC:-/washbot/perception/vehicle_polygon}"
output_topic="${WASHBOT_POLYGON_OUTPUT_TOPIC:-/washbot/perception/vehicle_polygon_transformed}"
source_frame="${WASHBOT_POLYGON_SOURCE_FRAME:-test_camera_optical_frame}"
target_frame="${WASHBOT_POLYGON_TARGET_FRAME:-odom}"

echo "ROS_DOMAIN_ID=${domain_id} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}"
echo "input=${input_topic} output=${output_topic} source=${source_frame} target=${target_frame}"
ros2 node list --no-daemon || true
topic_details="$(ros2 topic list -t --no-daemon || true)"
echo "${topic_details}"
topic_names="$(awk '{print $1}' <<<"${topic_details}")"

for topic in "${input_topic}" "${output_topic}" \
    /washbot/perception/polygon_tf/status /washbot_planner/vehicle_polygon; do
    echo "topic_info=${topic}"
    if grep -Fxq "${topic}" <<<"${topic_names}"; then
        ros2 topic info -v "${topic}" --no-daemon || true
    else
        echo "not present in this isolated graph"
    fi
done

echo "tf_check=${source_frame}->${target_frame}"
timeout 3s ros2 run tf2_ros tf2_echo "${target_frame}" "${source_frame}" || true

echo "clock_contract"
ros2 param get /polygon_tf_node use_sim_time || true

for topic in /cmd_vel /cmd_vel_nav /cmd_vel_final /cmd_vel_real_test; do
    if ! grep -Fxq "${topic}" <<<"${topic_names}"; then
        continue
    fi
    topic_info="$(ros2 topic info -v "${topic}" --no-daemon 2>/dev/null || true)"
    publishers="$(awk '/Publisher count:/ {print $3}' <<<"${topic_info}")"
    if [ -n "${publishers}" ] && [ "${publishers}" != "0" ]; then
        echo "FAIL: motion publisher detected on ${topic}: ${publishers}" >&2
        exit 1
    fi
done
echo "PASS_STATIC: no motion publisher detected in isolated domain."
