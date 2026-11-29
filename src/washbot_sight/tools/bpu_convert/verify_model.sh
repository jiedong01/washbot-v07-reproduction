#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd "$script_dir/../.." && pwd)"
model="${1:-$project_dir/models/bpu/segformer_b2_640x640_bayese.bin}"
logs="$script_dir/logs"

mkdir -p "$logs"
test -f "$model"
hrt_model_exec model_info --model_file "$model" 2>&1 | tee "$logs/board_model_info.log"
hrt_model_exec perf --model_file "$model" --frame_count 100 --thread_num 1 \
  2>&1 | tee "$logs/board_model_perf.log"
