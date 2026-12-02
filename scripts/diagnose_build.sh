#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
runtime_root="${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}"
mkdir -p "$project_dir/results/setup"
if [[ "${1:-}" == --official ]]; then
  prefix_dir="$(find "$runtime_root/smoke" -mindepth 1 -maxdepth 1 -type d -name 'official-kitti07-*' | sort | tail -n 1)"
  debug_dir="$project_dir/results/checks/official-debug-$(date -u +%Y%m%dT%H%M%SZ)"
  mkdir -p "$debug_dir"
  cd "$debug_dir"
  xvfb-run -a gdb --batch -ex run -ex 'thread apply all bt 16' --args \
    "$runtime_root/third_party/ORB_SLAM3/Examples/Stereo/stereo_kitti" \
    "$runtime_root/third_party/ORB_SLAM3/Vocabulary/ORBvoc.txt" \
    "$project_dir/data/manifests/kitti07-official.yaml" "$prefix_dir" \
    > "$project_dir/results/setup/official-exit-backtrace.log" 2>&1
  echo "Official example exit trace: results/setup/official-exit-backtrace.log"
  exit 0
fi
exec > >(tee "$project_dir/results/setup/build-diagnostics.log") 2>&1
for file in \
  "$runtime_root/third_party/Pangolin/build/src/CMakeFiles/pangolin.dir/flags.make" \
  "$runtime_root/third_party/ORB_SLAM3/build/CMakeFiles/ORB_SLAM3.dir/flags.make" \
  "$runtime_root/third_party/ORB_SLAM3/build/Thirdparty/g2o/CMakeFiles/g2o.dir/flags.make" \
  "$runtime_root/third_party/ORB_SLAM3/Thirdparty/g2o/build/CMakeFiles/g2o.dir/flags.make" \
  "$runtime_root/build/localization/CMakeFiles/stereo_runner.dir/flags.make"; do
  echo "$file"
  cat "$file"
done
if ! command -v gdb >/dev/null; then
  DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends gdb
fi
run_dir="$project_dir/results/kitti/debug-$(date -u +%Y%m%dT%H%M%SZ)"
gdb --batch -ex run -ex 'thread apply all bt 14' --args \
  "$runtime_root/build/localization/stereo_runner" \
  "$runtime_root/third_party/ORB_SLAM3/Vocabulary/ORBvoc.txt" \
  "$project_dir/data/manifests/kitti07-smoke.yaml" \
  "$project_dir/data/manifests/kitti07-smoke.csv" "$run_dir"
