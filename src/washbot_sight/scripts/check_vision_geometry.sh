#!/usr/bin/env bash

set -euo pipefail

if [ "${ROS_DOMAIN_ID:-0}" -eq 0 ] || [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: diagnostics require a non-zero local-only ROS domain" >&2
    exit 2
fi
topic_details="$(ros2 topic list -t --no-daemon || true)"
echo "${topic_details}"
for topic in \
    /washbot/perception/vehicle_mask \
    /washbot/camera/aligned_depth_to_color/image_raw \
    /washbot/camera/color/camera_info \
    /washbot/perception/vehicle_polygon_camera \
    /washbot/perception/geometry_diagnostics; do
    echo "topic_info=${topic}"
    ros2 topic info -v "${topic}" --no-daemon || true
done
topic_names="$(awk '{print $1}' <<<"${topic_details}")"
for topic in /cmd_vel /cmd_vel_nav /cmd_vel_final /cmd_vel_real_test; do
    if grep -Fxq "${topic}" <<<"${topic_names}"; then
        info="$(ros2 topic info -v "${topic}" --no-daemon 2>/dev/null || true)"
        publishers="$(awk '/Publisher count:/ {print $3}' <<<"${info}")"
        if [ -n "${publishers}" ] && [ "${publishers}" != "0" ]; then
            echo "FAIL: motion publisher detected on ${topic}" >&2
            exit 1
        fi
    fi
done
echo "PASS_ARM64: no motion publisher detected in isolated graph."
