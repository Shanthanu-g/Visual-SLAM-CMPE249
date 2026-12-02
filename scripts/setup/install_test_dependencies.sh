#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
runtime_root="${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}"
"$runtime_root/venv/bin/python" -m pip install -r "$project_dir/requirements-dev.txt"
"$runtime_root/venv/bin/python" -m pip freeze > "$project_dir/results/setup/python-packages-tests.txt"
