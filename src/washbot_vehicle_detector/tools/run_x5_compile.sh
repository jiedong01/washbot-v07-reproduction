#!/usr/bin/env bash
# Run only on the x86 development host, after prepare_conversion.py.
# Usage: bash run_x5_compile.sh PROJECT_ROOT RELATIVE_CONFIG_DIR [check|compile]
set -euo pipefail
task_root=$(realpath "${1:?project root required}")
task_config_dir=${2:?relative config directory required}
task_mode=${3:-compile}
case "$task_mode" in check|compile) ;; *) exit 2 ;; esac
case "$task_config_dir" in /*|*..*) echo 'Use a directory within the project' >&2; exit 2 ;; esac
if [[ $(uname -m) != x86_64 ]]; then
  echo 'Run model compilation on an x86_64 host' >&2
  exit 2
fi
test -f "$task_root/$task_config_dir/config.yaml"
test -d "$task_root/experiments/toolchain_pydeps"
docker run --rm --network none --memory 4g --cpus 6 \
  --user "$(id -u):$(id -g)" \
  -e PYTHONPATH=/work/experiments/toolchain_pydeps \
  --volume "$task_root:/work" --workdir "/work/$task_config_dir" \
  openexplorer/ai_toolchain_ubuntu_20_x5_cpu@sha256:088921b996c1dc508883e3aa815855466a43e33833aff2bdddaf21b3f523662a \
  /bin/bash -c '
    set -euo pipefail
    task_onnx=$(python3 -c "import yaml; print(yaml.safe_load(open(\"config.yaml\"))[\"model_parameters\"][\"onnx_model\"])")
    hb_mapper checker --model-type onnx --march bayes-e --model "$task_onnx"
    if [[ "$1" == compile ]]; then
      hb_mapper makertbin --model-type onnx --config config.yaml
    fi
  ' washbot_compile "$task_mode"
