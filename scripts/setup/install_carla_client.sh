#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
runtime_root="${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}"
"$runtime_root/venv/bin/python" -m pip install 'carla==0.9.15' 'networkx==2.8.8'
DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ffmpeg
"$runtime_root/venv/bin/python" -m pip freeze > "$project_dir/results/setup/python-packages-carla.txt"
"$runtime_root/venv/bin/python" -c 'import carla; print("CARLA client imported:", carla.__file__)'
