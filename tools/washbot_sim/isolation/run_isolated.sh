#!/usr/bin/env bash
# Test-only sandbox. No physical network or serial access is permitted.
set -euo pipefail
umask 077
WASHBOT_SIM_WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd -P)"
if [[ $# -lt 4 || "$1" != "--artifacts" || "$3" != "--" ]]; then
    printf 'Usage: %s --artifacts EXISTING_TASK_DIR -- COMMAND [ARG...]\n' "$0" >&2
    exit 2
fi
if [[ ! -d "$2" || -L "$2" ]]; then
    printf 'Refusing: artifact directory must already exist and not be a symlink\n' >&2
    exit 2
fi
WASHBOT_SIM_ARTIFACTS="$(cd -- "$2" && pwd -P)"
case "$WASHBOT_SIM_ARTIFACTS/" in
    "$WASHBOT_SIM_WORKSPACE"/codex_product/*/) ;;
    *) printf 'Refusing: artifacts must be below this workspace codex_product\n' >&2; exit 2 ;;
esac
shift 3
WASHBOT_SIM_RUN="$(mktemp -d "$WASHBOT_SIM_ARTIFACTS/isolation_XXXXXX")"
mkdir -m 700 "$WASHBOT_SIM_RUN/dev" "$WASHBOT_SIM_RUN/ros_home" "$WASHBOT_SIM_RUN/ros_logs" "$WASHBOT_SIM_RUN/xdg_config"
export WASHBOT_SIM_WORKSPACE WASHBOT_SIM_RUN
export ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export P6_TEST_PREFIX=/p6_ci ROS_NAMESPACE=/p6_ci ROS2CLI_DISABLE_DAEMON=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$WASHBOT_SIM_WORKSPACE/tools/washbot_sim/config/fastdds_loopback.xml"
export ROS_HOME="$WASHBOT_SIM_RUN/ros_home" ROS_LOG_DIR="$WASHBOT_SIM_RUN/ros_logs" XDG_CONFIG_HOME="$WASHBOT_SIM_RUN/xdg_config"
export BASE_TRANSPORT=udp BASE_LOCAL_IP=127.0.0.1 BASE_MCU_IP=127.0.0.2
export C1_SERIAL_PORT=/__washbot_isolated__/no_serial
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$WASHBOT_SIM_WORKSPACE${PYTHONPATH:+:$PYTHONPATH}"
exec unshare --user --map-root-user --mount --net --ipc --pid --mount-proc --fork bash -c '
set -euo pipefail
mount --make-rprivate /
# Keep the manual control lock fallback in a private /tmp.
mount -t tmpfs -o size=64m,mode=1777 tmpfs /tmp
mount -t tmpfs -o size=4m,mode=755 tmpfs "$WASHBOT_SIM_RUN/dev"
mkdir -p "$WASHBOT_SIM_RUN/dev/pts" "$WASHBOT_SIM_RUN/dev/shm"
chmod 1777 "$WASHBOT_SIM_RUN/dev/shm"
for name in null zero random urandom; do
    touch "$WASHBOT_SIM_RUN/dev/$name"
    mount --bind "/dev/$name" "$WASHBOT_SIM_RUN/dev/$name"
done
mount -t devpts -o newinstance,ptmxmode=0666,mode=0620 devpts "$WASHBOT_SIM_RUN/dev/pts"
ln -s pts/ptmx "$WASHBOT_SIM_RUN/dev/ptmx"
mount --rbind "$WASHBOT_SIM_RUN/dev" /dev
ip link set lo up
python3 -m tools.washbot_sim.isolation.check_transport
exec "$@"
' washbot-simulation "$@"
