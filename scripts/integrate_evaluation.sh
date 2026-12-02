#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="$project_dir/src${PYTHONPATH:+:$PYTHONPATH}"
export MPLBACKEND=Agg
cd "$project_dir"
exec "${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}/venv/bin/python" -u scripts/integrate_evaluation.py "$@"
