#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
exec "${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}/venv/bin/python" scripts/archive_carla_sources.py "$@"
