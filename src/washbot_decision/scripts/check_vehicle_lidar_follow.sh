#!/usr/bin/env bash

set -euo pipefail

if [ "${WASHBOT_FOLLOW_CHECK_ISOLATED:-0}" = "1" ] \
    && [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
    echo "FAIL: isolated follow check requires ROS_LOCALHOST_ONLY=1" >&2
    exit 2
fi

service_list="$(ros2 service list -t 2>/dev/null || true)"
topic_list="$(ros2 topic list -t 2>/dev/null || true)"
node_list="$(ros2 node list 2>/dev/null || true)"

missing=0
for svc in \
    /workbay_mapping/start \
    /workbay_mapping/abort; do
    if ! grep -Fq "${svc} [std_srvs/srv/Trigger]" <<<"${service_list}"; then
        echo "FAIL: missing Trigger service ${svc}" >&2
        missing=1
    fi
done

for topic in \
    /scan \
    /scan_raw \
    /workbay_mapping/state \
    /workbay_mapping/progress \
    /washbot/station/nfc_tag; do
    if ! grep -Fq "${topic} " <<<"${topic_list}"; then
        echo "FAIL: missing topic ${topic}" >&2
        missing=1
    fi
done

if ! grep -Fxq '/vehicle_lidar_follow_node' <<<"${node_list}"; then
    echo "FAIL: /vehicle_lidar_follow_node not in graph" >&2
    missing=1
fi

if ! grep -Fxq '/scan_fov_stitch' <<<"${node_list}"; then
    echo "FAIL: /scan_fov_stitch not in graph (expect sllidar_c1_arrow_fov)" >&2
    missing=1
fi

if [ "${missing}" -ne 0 ]; then
    exit 1
fi

scan_type="$(awk '$1=="/scan" {print $2}' <<<"${topic_list}")"
if [ "${scan_type}" != "[sensor_msgs/msg/LaserScan]" ]; then
    echo "WARN: /scan type unexpected: ${scan_type:-<missing>}" >&2
fi

if [ "${WASHBOT_FOLLOW_CHECK_ISOLATED:-0}" = "1" ]; then
    topic_names="$(awk '{print $1}' <<<"${topic_list}")"
    for topic in /cmd_vel /cmd_vel_final /cmd_vel_task; do
        if grep -Fxq "${topic}" <<<"${topic_names}"; then
            info="$(ros2 topic info -v "${topic}" 2>/dev/null || true)"
            publishers="$(awk '/Publisher count:/ {print $3}' <<<"${info}")"
            if [ -n "${publishers}" ] && [ "${publishers}" != "0" ]; then
                echo "FAIL: motion publisher detected on ${topic}" >&2
                exit 1
            fi
        fi
    done
    echo "PASS: follow graph present; no motion publisher in isolated check."
else
    echo "PASS: follow services/topics, scan_fov_stitch and vehicle_lidar_follow_node present."
fi
