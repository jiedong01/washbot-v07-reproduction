#!/usr/bin/env bash
# Uses only the existing base_driver_node and ROS interfaces.
set -e
source /opt/ros/humble/setup.bash
source /home/sunrise/ros2_ws/install/setup.bash
set -u
ws=/home/sunrise/ros2_ws
here=$(cd -- "$(dirname -- "$0")" && pwd)
state=/home/sunrise/washbot_joint_20260915_b9SuPQ/operator
mkdir -p "$state"
action=${1:-selfcheck}
case "$action" in
 start)
  if ss -lunp | grep -q ':20001 '; then echo 'UDP 20001 busy; refusing another driver'; exit 2; fi
  nohup "$ws/install/washbot_base_driver/lib/washbot_base_driver/base_driver_node" --ros-args --params-file "$ws/src/washbot_base_driver/config/base_driver_protocol5.yaml" --params-file "$ws/src/washbot_base_driver/config/base_driver_motion_only.yaml" > "$state/driver.log" 2>&1 < /dev/null &
  echo $! > "$state/driver.pid"
  echo 'Started motion_only driver with no mode or velocity input. Explicit prepare is required.'
  ;;
 status)
  timeout -s INT 8s ros2 topic echo --once /base/link_state
  ;;
 prepare)
  # Explicit deliberate recovery; never runs as part of default selfcheck/start.
  python3 "$here/zero_prepare.py"
  ;;
 selfcheck)
  python3 "$here/protocol5_motion_only_check.py" --output "$state/selfcheck-$(date +%Y%m%d-%H%M%S).jsonl"
  ;;
 bench)
  [[ ${2:-} == --bench ]] || { echo 'Requires bench --bench AXIS; raised chassis and onsite cutoff must be ready'; exit 2; }
  axis=${3:?forward/reverse/left/right required}
  python3 "$here/protocol5_motion_only_check.py" --bench --axis "$axis" --seconds .7 --output "$state/bench-$axis-$(date +%Y%m%d-%H%M%S).jsonl"
  ;;
 stop)
  pid=$(cat "$state/driver.pid")
  [[ $pid =~ ^[0-9]+$ ]] || exit 2
  executable=$(readlink -f "/proc/$pid/exe" || true)
  [[ $executable == "$ws/build/washbot_base_driver/base_driver_node" ]] || { echo 'PID identity mismatch; inspect process instead'; exit 2; }
  kill -INT "$pid"
  for i in {1..30}; do kill -0 "$pid" 2>/dev/null || break; sleep .1; done
  if ss -lunp | grep -q ':20001 '; then echo 'Driver has not released port; inspect driver.log and use onsite cutoff'; exit 3; fi
  echo 'Driver stopped. MCU timeout protection remains active; next start needs deliberate recovery.'
  ;;
 *) echo 'Usage: motion_only.sh {start|status|prepare|selfcheck|bench --bench AXIS|stop}'; exit 2;;
esac
