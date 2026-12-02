#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
runtime_root="${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}"
python="$runtime_root/venv/bin/python"
run_id="${1:-kitti07-smoke-$(date -u +%Y%m%dT%H%M%SZ)}"
if [[ ! "$run_id" =~ ^[A-Za-z0-9_-]+$ ]]; then
  echo "Run id must contain letters, digits, underscores, and hyphens only." >&2
  exit 2
fi
run_dir="$project_dir/results/kitti/$run_id"
mkdir -p "$project_dir/data/manifests" "$project_dir/results/kitti"
if [[ -e "$run_dir" ]]; then
  echo "Refusing to overwrite $run_dir" >&2
  exit 1
fi
"$python" "$project_dir/scripts/prepare_kitti.py" \
  --sequence-dir "$project_dir/data/kitti/dataset/sequences/07" \
  --output "$project_dir/data/manifests/kitti07-smoke.csv" --max-frames 300
"$runtime_root/build/localization/stereo_runner" \
  "$runtime_root/third_party/ORB_SLAM3/Vocabulary/ORBvoc.txt" \
  "$project_dir/data/manifests/kitti07-smoke.yaml" \
  "$project_dir/data/manifests/kitti07-smoke.csv" "$run_dir" \
  > "$project_dir/results/kitti/$run_id.log" 2>&1
cp -- "$project_dir/data/manifests/kitti07-smoke.yaml" "$run_dir/settings.yaml"
cp -- "$project_dir/results/setup/environment.json" "$run_dir/environment.json"
"$python" "$project_dir/scripts/capture_run.py" --run-dir "$run_dir" \
  --manifest "$project_dir/data/manifests/kitti07-smoke.csv" \
  --settings "$project_dir/data/manifests/kitti07-smoke.yaml" \
  --binary "$runtime_root/build/localization/stereo_runner"
"$python" "$project_dir/scripts/evaluate_kitti.py" --run-dir "$run_dir" \
  --ground-truth "$project_dir/data/kitti/dataset/poses/07.txt" \
  --timestamps "$project_dir/data/kitti/dataset/sequences/07/times.txt" \
  --label "Smoke test: KITTI 07, first 300 stereo pairs" \
  > "$run_dir/evaluation.log" 2>&1
echo "Smoke-test outputs: $run_dir"
cat "$run_dir/metrics.json"
