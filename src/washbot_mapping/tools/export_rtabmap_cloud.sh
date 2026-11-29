#!/usr/bin/env bash
# Export a WashBot RTAB-Map database to a PLY cloud. Does not live in washbot_sight.
# Edge bleeding + radius noise cut the white streaks at each RGB-D frame silhouette.
set -euo pipefail

if [ "$#" -lt 1 ]; then
    echo "用法: $0 <rtabmap.db> [output_dir] [output_name]" >&2
    exit 2
fi

database_path="$1"
output_dir="${2:-$(dirname "${database_path}")/exports}"
output_name="${3:-rtab_cloud}"

if [ ! -f "${database_path}" ]; then
    echo "[错误] 找不到数据库：${database_path}" >&2
    exit 1
fi
if ! command -v rtabmap-export >/dev/null 2>&1; then
    echo "[错误] 找不到 rtabmap-export" >&2
    exit 1
fi

# 0.08 m ≈ 80 mm: invalidate neighbor pixels whose depth jumps more than this.
edge_bleeding_error="${RTAB_EXPORT_EDGE_BLEEDING:-0.08}"
noise_radius="${RTAB_EXPORT_NOISE_RADIUS:-0.05}"
noise_k="${RTAB_EXPORT_NOISE_K:-8}"
max_range="${RTAB_EXPORT_MAX_RANGE:-4}"
voxel="${RTAB_EXPORT_VOXEL:-0.01}"

mkdir -p "${output_dir}"
echo "[export] edge_bleeding=${edge_bleeding_error} noise_radius=${noise_radius} noise_k=${noise_k} max_range=${max_range} voxel=${voxel}"
exec rtabmap-export --cloud \
    --output_dir "${output_dir}" \
    --output "${output_name}" \
    --edge_bleeding_error "${edge_bleeding_error}" \
    --noise_radius "${noise_radius}" \
    --noise_k "${noise_k}" \
    --max_range "${max_range}" \
    --voxel "${voxel}" \
    "${database_path}"
