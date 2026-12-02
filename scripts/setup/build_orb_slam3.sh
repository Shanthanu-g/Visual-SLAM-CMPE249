#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
runtime_root="${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}"
jobs="${CMPE249_BUILD_JOBS:-2}"
mkdir -p "$runtime_root/third_party" "$runtime_root/install" "$project_dir/results/setup"
exec > >(tee -a "$project_dir/results/setup/build.log") 2>&1
lock_value() {
  python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))[sys.argv[2]][sys.argv[3]])' "$project_dir/dependencies.lock.json" "$1" "$2"
}
fetch_source() {
  local name="$1" path="$2" revision
  revision="$(lock_value "$name" commit)"
  if [[ ! -d "$path/.git" ]]; then
    git init "$path"
    git -C "$path" remote add origin "$(lock_value "$name" url)"
    git -C "$path" fetch --depth 1 origin "$revision"
    git -C "$path" checkout --detach FETCH_HEAD
  fi
  if [[ "$(git -C "$path" rev-parse HEAD)" != "$revision" ]]; then
    echo "Unexpected upstream revision in $path; refusing to overwrite it." >&2
    exit 1
  fi
}
pangolin_dir="$runtime_root/third_party/Pangolin"
orb_dir="$runtime_root/third_party/ORB_SLAM3"
fetch_source pangolin "$pangolin_dir"
cmake -S "$pangolin_dir" -B "$pangolin_dir/build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$runtime_root/install" \
  -DCMAKE_CXX_STANDARD=14 -DCMAKE_CXX_STANDARD_REQUIRED=ON -DCMAKE_CXX_FLAGS=-march=native \
  -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF \
  -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_PANGOLIN_VIDEO=OFF \
  -DBUILD_PANGOLIN_LIBOPENEXR=OFF
cmake --build "$pangolin_dir/build" --parallel "$jobs"
cmake --install "$pangolin_dir/build"
fetch_source orb_slam3 "$orb_dir"
# Pangolin's headers require C++14 with the Ubuntu 22.04 toolchain.
# Preserve the exact upstream revision and retain this compatibility diff.
python3 - "$orb_dir" <<'PY'
from pathlib import Path
import sys
root = Path(sys.argv[1])
for relative in ('CMakeLists.txt', 'Thirdparty/DBoW2/CMakeLists.txt',
                 'Thirdparty/g2o/CMakeLists.txt', 'Thirdparty/Sophus/CMakeLists.txt'):
    path = root / relative
    text = path.read_text()
    path.write_text(text.replace('-std=c++11', '-std=c++14'))
# Upstream Settings::operator<< dereferences originalCalib2_ for Rectified
# stereo even though readCamera2 does not allocate it in that mode.
settings = root / 'src/Settings.cc'
text = settings.read_text()
before, after = text.split('ostream &operator<<', 1)
old = 'if(settings.sensor_ == System::STEREO || settings.sensor_ == System::IMU_STEREO){'
new = 'if((settings.sensor_ == System::STEREO || settings.sensor_ == System::IMU_STEREO) && settings.cameraType_ != Settings::Rectified){'
if new not in after:
    if old not in after:
        raise RuntimeError('Upstream settings display changed; inspect before patching')
    after = after.replace(old, new, 1)
    settings.write_text(before + 'ostream &operator<<' + after)
# Shutdown's documented contract requires all workers to stop before exports.
# Upstream comments out those waits, leaving the viewer alive at process exit.
system = root / 'src/System.cc'
text = system.read_text()
marker = '// CMPE249: finish and join workers before trajectory export.'
if marker not in text:
    anchor = '    mpLoopCloser->RequestFinish();\n'
    if text.count(anchor) != 1:
        raise RuntimeError('Unexpected upstream shutdown implementation')
    wait = '''    // CMPE249: finish and join workers before trajectory export.
    const bool calledFromViewer = mpViewer && mptViewer->get_id() == std::this_thread::get_id();
    if(mpViewer) mpViewer->RequestFinish();
    while(!mpLocalMapper->isFinished() || !mpLoopCloser->isFinished() ||
          mpLoopCloser->isRunningGBA() || (mpViewer && !calledFromViewer && !mpViewer->isFinished()))
        usleep(5000);
    if(mptLocalMapping->joinable()) mptLocalMapping->join();
    if(mptLoopClosing->joinable()) mptLoopClosing->join();
    if(mpViewer && !calledFromViewer && mptViewer->joinable()) mptViewer->join();
'''
    text = text.replace(anchor, anchor + wait, 1)
    system.write_text(text)
# The X11/OpenGL context otherwise survives until static library teardown,
# where Mesa's display cleanup crashes under the verified WSL/Xvfb setup.
viewer = root / 'src/Viewer.cc'
text = viewer.read_text()
marker = '// CMPE249: destroy graphics resources on their owning thread.'
if marker not in text:
    anchor = '    SetFinish();\n'
    if text.count(anchor) != 1:
        raise RuntimeError('Unexpected upstream viewer shutdown implementation')
    text = text.replace(anchor, '''    // CMPE249: destroy graphics resources on their owning thread.
    cv::destroyWindow("ORB-SLAM3: Current Frame");
    pangolin::DestroyWindow("ORB-SLAM3: Map Viewer");
''' + anchor, 1)
    viewer.write_text(text)
PY
# g2o defaults to the compiler's language standard (C++17 on GCC 11), while
# ORB-SLAM3 explicitly uses C++14. Eigen's over-aligned allocation ABI differs
# between those standards. Set the same standard and architecture everywhere.
for library in DBoW2 g2o Sophus; do
  cmake -S "$orb_dir/Thirdparty/$library" -B "$orb_dir/Thirdparty/$library/build" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=14 -DCMAKE_CXX_STANDARD_REQUIRED=ON
  cmake --build "$orb_dir/Thirdparty/$library/build" --parallel "$jobs"
done
if [[ ! -f "$orb_dir/Vocabulary/ORBvoc.txt" ]]; then
  tar -xf "$orb_dir/Vocabulary/ORBvoc.txt.tar.gz" -C "$orb_dir/Vocabulary"
fi
cmake -S "$orb_dir" -B "$orb_dir/build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$runtime_root/install" \
  -DCMAKE_CXX_STANDARD=14 -DCMAKE_CXX_STANDARD_REQUIRED=ON
cmake --build "$orb_dir/build" --target ORB_SLAM3 stereo_kitti stereo_euroc --parallel "$jobs"
git -C "$orb_dir" diff > "$project_dir/results/setup/orb-compatibility.patch"
dpkg-query -W > "$project_dir/results/setup/ubuntu-packages.tsv"
python3 "$project_dir/scripts/setup/capture_environment.py" \
  --runtime-root "$runtime_root" --output "$project_dir/results/setup/environment.json"
echo "ORB-SLAM3 baseline build finished."
