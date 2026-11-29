#!/usr/bin/env bash

set -eo pipefail

install_prefix="${1:-$(pwd)/install}"
result_dir="${2:-/tmp/protocol5_loopback_$(date +%Y%m%d_%H%M%S)}"

source /opt/ros/humble/setup.bash
source "${install_prefix}/setup.bash"
set -u

mkdir -p "${result_dir}"

process_seed=$$
export ROS_DOMAIN_ID=$((180 + process_seed % 20))
export ROS_LOCALHOST_ONLY=1
host_port=$((32000 + process_seed % 1000))
mcu_port=$((host_port + 1))

fake_pid=""
driver_pid=""

cleanup() {
  if [[ -n "${driver_pid}" ]]; then
    kill -TERM "${driver_pid}" 2>/dev/null || true
    wait "${driver_pid}" 2>/dev/null || true
  fi
  if [[ -n "${fake_pid}" ]]; then
    kill -TERM "${fake_pid}" 2>/dev/null || true
    wait "${fake_pid}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

base_share="$(ros2 pkg prefix --share washbot_base_driver)"
package_prefix="$(ros2 pkg prefix washbot_base_driver)"
base_executable="${package_prefix}/lib/washbot_base_driver/base_driver_node"
loopback_executable="${package_prefix}/lib/washbot_base_driver/protocol5_loopback"

"${loopback_executable}" fake \
  --transport udp \
  --listen-ip 127.0.0.2 \
  --listen-port "${mcu_port}" \
  --host-ip 127.0.0.1 \
  --host-port "${host_port}" \
  --boot-id 100 \
  --camera-feedback \
  --inject-bad-frames-after 2.0 \
  --disconnect-after 4.0 \
  --disconnect-duration 1.0 \
  --reboot-after 7.0 \
  --run-for 11.0 \
  --stats-json "${result_dir}/fake.json" \
  --log-level INFO \
  >"${result_dir}/fake.log" 2>&1 &
fake_pid=$!

sleep 0.3

"${base_executable}" --ros-args \
  --params-file "${base_share}/config/base_driver_protocol5.yaml" \
  -p local_ip:=127.0.0.1 \
  -p mcu_ip:=127.0.0.2 \
  -p local_port:="${host_port}" \
  -p mcu_port:="${mcu_port}" \
  -p verify_mcu_ip:=true \
  -p verify_mcu_port:=true \
  -p state_timeout_ms:=300 \
  -p system_state_timeout_ms:=300 \
  -p session_id:=4660 \
  >"${result_dir}/base_driver.log" 2>&1 &
driver_pid=$!

sleep 0.5

set +e
"${loopback_executable}" observe \
  --duration 9.5 \
  --expect-bad-frames \
  --expect-disconnect \
  --expect-restart \
  --output "${result_dir}/host.json" \
  >"${result_dir}/observer.log" 2>&1
observer_status=$?
set -e

wait "${fake_pid}"
fake_pid=""
kill -TERM "${driver_pid}" 2>/dev/null || true
wait "${driver_pid}" 2>/dev/null || true
driver_pid=""

set +e
"${loopback_executable}" accept \
  --fake "${result_dir}/fake.json" \
  --host "${result_dir}/host.json" \
  --output "${result_dir}/acceptance.json"
acceptance_status=$?
set -e

if [[ ${observer_status} -ne 0 || ${acceptance_status} -ne 0 ]]; then
  echo "Protocol 5 UDP loopback failed; evidence: ${result_dir}" >&2
  exit 1
fi

echo "Protocol 5 UDP loopback passed; evidence: ${result_dir}"
