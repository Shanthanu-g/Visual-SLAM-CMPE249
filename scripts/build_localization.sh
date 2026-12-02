#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
runtime_root="${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}"
build_dir="$runtime_root/build/localization"
mkdir -p "$project_dir/results/setup"
python3 "$project_dir/scripts/setup/enable_live_diagnostics.py"
# CMake embeds the absolute source path; the workspace can move on the host.
python3 - "$project_dir" "$build_dir" <<'PY'
from pathlib import Path
import sys
cache = Path(sys.argv[2]) / 'CMakeCache.txt'
if cache.exists():
    home = next((line.split('=', 1)[1] for line in cache.read_text().splitlines()
                 if line.startswith('CMAKE_HOME_DIRECTORY:INTERNAL=')), None)
    if home is not None and home != sys.argv[1]:
        cache.unlink()  # Generated configuration only; keep sources and libraries.
        print('Refreshing CMake configuration after workspace relocation.')
PY
cmake -S "$project_dir" -B "$build_dir" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$runtime_root/install" \
  -DORB_SLAM3_ROOT="$runtime_root/third_party/ORB_SLAM3" \
  > "$project_dir/results/setup/adapter-build.log" 2>&1
cmake --build "$build_dir" --parallel 4 \
  >> "$project_dir/results/setup/adapter-build.log" 2>&1
echo "Instrumented stereo runner ready: $runtime_root/build/localization/stereo_runner"
