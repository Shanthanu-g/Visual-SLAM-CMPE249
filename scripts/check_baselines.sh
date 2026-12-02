#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$project_dir/results/setup"
status_file="$project_dir/results/setup/validation.status"
echo running > "$status_file"
trap 'result=$?; echo "exit_code=$result" > "$status_file"' EXIT
if [[ "${1:-}" == --rebuild-upstream ]]; then
  echo "Building pinned upstream dependencies; details in results/setup/rebuild-session.log"
  bash "$project_dir/scripts/setup/build_orb_slam3.sh" > "$project_dir/results/setup/rebuild-session.log" 2>&1
fi
bash "$project_dir/scripts/build_localization.sh"
bash "$project_dir/scripts/verify_localization.sh"
bash "$project_dir/scripts/run_official_smoke.sh"
bash "$project_dir/scripts/run_kitti_smoke.sh"
"${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}/venv/bin/python" "$project_dir/scripts/check_no_features.py"
