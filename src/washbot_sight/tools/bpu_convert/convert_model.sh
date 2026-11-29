#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd "$script_dir/../.." && pwd)"
image="${RDK_X5_TOOLCHAIN_IMAGE:-openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8}"
logs="$script_dir/logs"

mkdir -p "$project_dir/models/onnx" "$project_dir/models/bpu" "$logs"

if [[ -n "${RDK_X5_TOOLCHAIN_PYTHON:-}" ]]; then
  toolchain_bin="$(dirname "$RDK_X5_TOOLCHAIN_PYTHON")"
  export PATH="$toolchain_bin:$PATH"
  export RDK_X5_HB_MAPPER="${RDK_X5_HB_MAPPER:-$toolchain_bin/hb_mapper}"
  export PYTHONNOUSERSITE=1
  "$script_dir/run_conversion.sh"
elif command -v hb_mapper >/dev/null 2>&1; then
  "$script_dir/run_conversion.sh"
else
  docker image inspect "$image" >/dev/null
  docker run --rm \
    -v "$project_dir:/workspace" \
    -w /workspace \
    "$image" \
    bash tools/bpu_convert/run_conversion.sh
fi

bin_path="$(find "$script_dir/output" -maxdepth 2 -type f -name '*.bin' | head -1)"
if [[ -z "$bin_path" ]]; then
  echo "No BPU .bin produced under $script_dir/output" >&2
  exit 1
fi
cp "$bin_path" "$project_dir/models/bpu/segformer_b2_640x640_bayese.bin"
sha256sum "$project_dir/models/bpu/segformer_b2_640x640_bayese.bin" | tee "$logs/bpu_model.sha256"
