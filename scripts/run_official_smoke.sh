#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
runtime_root="${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}"
orb_dir="$runtime_root/third_party/ORB_SLAM3"
run_id="official-kitti07-$(date -u +%Y%m%dT%H%M%SZ)"
prefix_dir="$runtime_root/smoke/$run_id"
run_dir="$project_dir/results/kitti/$run_id"
mkdir -p "$prefix_dir" "$run_dir" "$project_dir/data/manifests"
"$runtime_root/venv/bin/python" "$project_dir/scripts/prepare_kitti.py" \
  --sequence-dir "$project_dir/data/kitti/dataset/sequences/07" \
  --output "$project_dir/data/manifests/kitti07-official.csv" --max-frames 100
ln -s "$project_dir/data/kitti/dataset/sequences/07/image_0" "$prefix_dir/image_0"
ln -s "$project_dir/data/kitti/dataset/sequences/07/image_1" "$prefix_dir/image_1"
head -n 100 "$project_dir/data/kitti/dataset/sequences/07/times.txt" > "$prefix_dir/times.txt"
cd "$run_dir"
xvfb-run -a "$orb_dir/Examples/Stereo/stereo_kitti" \
  "$orb_dir/Vocabulary/ORBvoc.txt" "$project_dir/data/manifests/kitti07-official.yaml" \
  "$prefix_dir" > official.log 2>&1
test -s CameraTrajectory.txt
echo "Official stereo example completed: $run_dir"
