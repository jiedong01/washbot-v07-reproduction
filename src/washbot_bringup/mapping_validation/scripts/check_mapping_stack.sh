#!/usr/bin/env bash

set -o pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "${script_dir}/check_mapping_graph.py" "$@"
