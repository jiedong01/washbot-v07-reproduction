#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd "$script_dir/../.." && pwd)"
python_bin="${RDK_X5_TOOLCHAIN_PYTHON:-python3}"
mapper_bin="${RDK_X5_HB_MAPPER:-hb_mapper}"

cd "$project_dir"
mkdir -p models/onnx models/bpu "$script_dir/logs"

"$python_bin" tools/bpu_convert/make_compatible_onnx.py \
  models/best2.onnx models/onnx/best2_opset11.onnx \
  2>&1 | tee tools/bpu_convert/logs/compatible_onnx.log
"$python_bin" tools/bpu_convert/inspect_onnx.py \
  models/onnx/best2_opset11.onnx \
  2>&1 | tee tools/bpu_convert/logs/inspect_compatible.log
"$mapper_bin" checker --model-type onnx \
  --model models/onnx/best2_opset11.onnx --march bayes-e \
  2>&1 | tee tools/bpu_convert/logs/checker.log
"$mapper_bin" makertbin --model-type onnx \
  --config tools/bpu_convert/config.yaml \
  2>&1 | tee tools/bpu_convert/logs/convert.log
