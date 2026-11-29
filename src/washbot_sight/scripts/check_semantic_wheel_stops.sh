#!/usr/bin/env bash

set -euo pipefail

if [ "${WASHBOT_SEMANTIC_CHECK_ISOLATED:-0}" = "1" ]; then
    if [ "${ROS_LOCALHOST_ONLY:-}" != "1" ]; then
        echo "FAIL: isolated semantic check requires ROS_LOCALHOST_ONLY=1" >&2
        exit 2
    fi
    if [ "${ROS_DOMAIN_ID:-0}" -eq 0 ]; then
        echo "FAIL: isolated semantic check requires non-zero ROS_DOMAIN_ID" >&2
        exit 2
    fi
fi

service_list="$(ros2 service list -t 2>/dev/null || true)"
topic_list="$(ros2 topic list -t 2>/dev/null || true)"
node_list="$(ros2 node list 2>/dev/null || true)"

missing=0
for svc in \
    /washbot/semantic/capture \
    /washbot/semantic/reset \
    /washbot/semantic/localize_wheels; do
    if ! grep -Fq "${svc} [std_srvs/srv/Trigger]" <<<"${service_list}"; then
        echo "FAIL: missing Trigger service ${svc}" >&2
        missing=1
    fi
done

for topic in \
    /washbot/map/vehicle_parts_cloud \
    /washbot/map/wheel_stop_poses; do
    if ! grep -Fq "${topic} " <<<"${topic_list}"; then
        echo "FAIL: missing topic ${topic}" >&2
        missing=1
    fi
done

if [ "${missing}" -ne 0 ]; then
    exit 1
fi

for node in /tagged_keyframe_node /wheel_stop_node; do
    if ! grep -Fxq "${node}" <<<"${node_list}"; then
        echo "WARN: node ${node} not visible (stack may still be starting)" >&2
    fi
done

if [ "${WASHBOT_SEMANTIC_CHECK_ISOLATED:-0}" = "1" ]; then
    topic_names="$(awk '{print $1}' <<<"${topic_list}")"
    for topic in /cmd_vel /cmd_vel_nav /cmd_vel_final /cmd_vel_real_test \
        /cmd_vel_task; do
        if grep -Fxq "${topic}" <<<"${topic_names}"; then
            info="$(ros2 topic info -v "${topic}" 2>/dev/null || true)"
            publishers="$(awk '/Publisher count:/ {print $3}' <<<"${info}")"
            if [ -n "${publishers}" ] && [ "${publishers}" != "0" ]; then
                echo "FAIL: motion publisher detected on ${topic}" >&2
                exit 1
            fi
        fi
    done
    echo "PASS: semantic services/topics present; no motion publisher in isolated graph."
else
    echo "PASS: semantic services/topics present (domain ${ROS_DOMAIN_ID:-0})."
fi
