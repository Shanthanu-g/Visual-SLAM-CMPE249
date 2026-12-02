#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="$project_dir/src${PYTHONPATH:+:$PYTHONPATH}"
cd "$project_dir"
"${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}/venv/bin/python" -m pytest -q tests
git diff --check
if [[ $# -gt 0 ]]; then
  "${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}/venv/bin/python" scripts/verify_carla_bundle.py "$1"
fi
