#!/usr/bin/env bash

set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "${WS}/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${PROTOCOL43B_TEST_DOMAIN_ID:-143}"
export ROS_LOCALHOST_ONLY=1
export ROS2CLI_DISABLE_DAEMON=1

if ! [[ "${ROS_DOMAIN_ID}" =~ ^[0-9]+$ ]] || [ "${ROS_DOMAIN_ID}" -eq 0 ]; then
    echo "PROTOCOL43B_TEST_DOMAIN_ID必须是非零整数。" >&2
    exit 2
fi

prefix="$(ros2 pkg prefix washbot_base_driver)"
base="${prefix}/lib/washbot_base_driver/base_driver_node"
probe="${prefix}/lib/washbot_base_driver/protocol43b_fake_probe"
config="${prefix}/share/washbot_base_driver/config/base_driver.yaml"
fake="${WS}/src/washbot_base_driver/tools/fake_mcu_protocol4.py"
for path in "${base}" "${probe}" "${config}" "${fake}"; do
    [ -e "${path}" ] || {
        echo "缺少测试文件：${path}" >&2
        exit 2
    }
done

run_dir="/tmp/washbot_protocol43b_fake_${USER:-user}_${ROS_DOMAIN_ID}_$$"
mkdir -p "${run_dir}"
fake_pid=""
base_pid=""

cleanup_case() {
    if [[ "${base_pid}" =~ ^[0-9]+$ ]] && kill -0 "${base_pid}" 2>/dev/null; then
        kill -TERM "${base_pid}" 2>/dev/null || true
        wait "${base_pid}" 2>/dev/null || true
    fi
    if [[ "${fake_pid}" =~ ^[0-9]+$ ]] && kill -0 "${fake_pid}" 2>/dev/null; then
        kill -TERM "${fake_pid}" 2>/dev/null || true
        wait "${fake_pid}" 2>/dev/null || true
    fi
    fake_pid=""
    base_pid=""
}
trap cleanup_case EXIT INT TERM HUP

run_case() {
    local name="$1"
    local profile="$2"
    shift 2
    local offset listen_port host_port
    local -a fake_args

    offset=$((10#${BASHPID: -3} + ${#name} * 7))
    listen_port=$((24000 + offset % 1000))
    host_port=$((listen_port + 1000))
    fake_args=(
        python3 "${fake}"
        --transport udp
        --listen-ip 127.0.0.1
        --listen-port "${listen_port}"
        --host-ip 127.0.0.1
        --host-port "${host_port}"
        --base-state-rate 20
        --ultrasonic-rate 20
        --stats-interval 1
        --log-level INFO
        "$@"
    )

    echo "[fake case] ${name} profile=${profile} domain=${ROS_DOMAIN_ID} ports=${listen_port}/${host_port}"
    "${fake_args[@]}" >"${run_dir}/${name}_fake.log" 2>&1 &
    fake_pid=$!
    "${base}" --ros-args --params-file "${config}" \
        -p "protocol_version:='${profile}'" \
        -p transport:=udp \
        -p local_ip:=127.0.0.1 \
        -p mcu_ip:=127.0.0.1 \
        -p "mcu_port:=${listen_port}" \
        -p "local_port:=${host_port}" \
        -p verify_udp_peer:=false \
        -p verify_mcu_ip:=false \
        -p verify_mcu_port:=false \
        -p cmd_topic:=/cmd_vel_fake_protocol43b \
        -p publish_tf:=false \
        -p autonomous_mode:=false \
        -p max_vx:=0.05 \
        -p max_wz:=0.10 \
        >"${run_dir}/${name}_base.log" 2>&1 &
    base_pid=$!

    sleep 0.7
    if [ "${profile}" = "4.2" ]; then
        "${probe}" --case profile42
    else
        "${probe}" --case "${name}"
    fi
    cleanup_case
}

# These are loopback-only fake-MCU commands in an isolated ROS domain. The
# script contains no 192.168.10.5 endpoint and cannot reach the real chassis.
run_named_case() {
    case "$1" in
        normal) run_case normal 4.3 --protocol43-scenario normal ;;
        front) run_case front 4.3 --protocol43-scenario front_obstacle ;;
        rear) run_case rear 4.3 --protocol43-scenario rear_obstacle ;;
        rotate_left)
            run_case rotate_left 4.3 --protocol43-scenario left_obstacle
            ;;
        rotate_right)
            run_case rotate_right 4.3 --protocol43-scenario right_obstacle
            ;;
        fault)
            run_case fault 4.3 --protocol43-scenario single_fault \
                --protocol43-scenario-after 5.0
            ;;
        timeout)
            run_case timeout 4.3 --protocol43-scenario normal \
                --drop-ultrasonic-after 5.0
            ;;
        recovery)
            run_case recovery 4.3 --protocol43-scenario front_obstacle \
                --protocol43-scenario-after 4.0 \
                --protocol43-recover-after 6.5
            ;;
        profile42)
            run_case profile42 4.2 --protocol43-scenario single_fault
            ;;
        *) echo "未知fake测试场景：$1" >&2; return 2 ;;
    esac
}

if [ "$#" -eq 0 ]; then
    set -- normal front rear rotate_left rotate_right fault timeout recovery profile42
fi
for requested_case in "$@"; do
    run_named_case "${requested_case}"
    sleep 0.5
done

echo "PASS Protocol 4.3-B fake MCU integration; logs=${run_dir}"
