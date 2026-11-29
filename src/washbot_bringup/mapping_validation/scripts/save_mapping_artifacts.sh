#!/usr/bin/env bash

set -o pipefail

if [ "$#" -ne 1 ]; then
    echo "usage: $0 ABSOLUTE_OUTPUT_PREFIX" >&2
    exit 2
fi
prefix="$1"
if [[ "${prefix}" != /* ]]; then
    echo "FAIL: output prefix must be absolute" >&2
    exit 2
fi
name="$(basename "${prefix}")"
if ! [[ "${name}" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]]; then
    echo "FAIL: invalid map name" >&2
    exit 2
fi
if ! [[ "${ROS_DOMAIN_ID:-}" =~ ^[0-9]+$ ]] || [ "${ROS_DOMAIN_ID}" -eq 0 ]; then
    echo "FAIL: map save requires an isolated non-zero ROS_DOMAIN_ID" >&2
    exit 2
fi

for suffix in .yaml .pgm .png .posegraph .data; do
    if [ -e "${prefix}${suffix}" ]; then
        echo "FAIL: refusing to overwrite ${prefix}${suffix}" >&2
        exit 2
    fi
done

info="$(timeout 8s ros2 topic info /map --no-daemon --spin-time 2.0 2>/dev/null || true)"
publishers="$(printf '%s\n' "${info}" | awk '/Publisher count:/ {print $3; exit}')"
if [ "${publishers:-0}" -ne 1 ]; then
    echo "FAIL: /map must have exactly one publisher" >&2
    exit 1
fi
if ! timeout 8s ros2 service list --no-daemon 2>/dev/null \
    | grep -Fxq /slam_toolbox/serialize_map; then
    echo "FAIL: /slam_toolbox/serialize_map is unavailable" >&2
    exit 1
fi

mkdir -p "$(dirname "${prefix}")"
ros2 run nav2_map_server map_saver_cli -f "${prefix}" || exit 1
timeout 30s ros2 service call \
    /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '${prefix}'}" || exit 1

for suffix in .yaml .posegraph .data; do
    if [ ! -s "${prefix}${suffix}" ]; then
        echo "FAIL: missing saved artifact ${prefix}${suffix}" >&2
        exit 1
    fi
done
if [ ! -s "${prefix}.pgm" ] && [ ! -s "${prefix}.png" ]; then
    echo "FAIL: missing raster image" >&2
    exit 1
fi

echo "PASS_OFFLINE: raster map and pose graph saved at ${prefix}"
