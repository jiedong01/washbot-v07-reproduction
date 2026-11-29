#!/usr/bin/env bash

set -o pipefail

if ! [[ "${ROS_DOMAIN_ID:-}" =~ ^[0-9]+$ ]] || [ "${ROS_DOMAIN_ID}" -eq 0 ]; then
    echo "FAIL: refusing cleanup without a non-zero ROS_DOMAIN_ID" >&2
    exit 2
fi

run_dir="${WASHBOT_MAPPING_RUN_DIR:-/tmp/washbot_mapping_validation_${USER}_${ROS_DOMAIN_ID}}"
case "${run_dir}" in
    /tmp/washbot_mapping_validation_*) ;;
    *) echo "FAIL: unsafe validation run directory: ${run_dir}" >&2; exit 2 ;;
esac

if [ ! -d "${run_dir}" ]; then
    echo "PASS_STATIC: no validation run directory"
    exit 0
fi

for pid_file in "${run_dir}"/*.pid; do
    [ -e "${pid_file}" ] || continue
    pid="$(head -n 1 "${pid_file}")"
    if ! [[ "${pid}" =~ ^[0-9]+$ ]]; then
        echo "FAIL: invalid PID record ${pid_file}" >&2
        exit 2
    fi
    command="$(ps -o args= -p "${pid}" 2>/dev/null || true)"
    if [ -n "${command}" ]; then
        case "${command}" in
            *washbot_mapping_validation*|*"ros2 bag play"*)
                kill -TERM -- "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true
                ;;
            *)
                echo "FAIL: PID ${pid} is not a validation process: ${command}" >&2
                exit 2
                ;;
        esac
    fi
    rm -f -- "${pid_file}"
done

echo "PASS_STATIC: validation-owned processes stopped"
