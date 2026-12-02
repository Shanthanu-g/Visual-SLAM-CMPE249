#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
runtime_root="${CMPE249_RUNTIME_ROOT:-/opt/cmpe249}"
if [[ "$(id -u)" -ne 0 ]]; then
  echo "Run this setup script as root inside the project Ubuntu distribution." >&2
  exit 1
fi
source /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 22.04 ]]; then
  echo "This build is configured for Ubuntu 22.04; found $PRETTY_NAME." >&2
  exit 1
fi
export DEBIAN_FRONTEND=noninteractive
mkdir -p "$runtime_root" "$project_dir/results/setup"
exec > >(tee -a "$project_dir/results/setup/bootstrap.log") 2>&1
apt-get update
apt-get install -y --no-install-recommends \
  iproute2 build-essential cmake git ca-certificates curl unzip pkg-config \
  libeigen3-dev libopencv-dev libglew-dev libgl1-mesa-dev libegl1-mesa-dev \
  libx11-dev libjpeg-dev libpng-dev libboost-serialization-dev libssl-dev \
  python3 python3-venv python3-pip xvfb xauth mesa-utils
python3 -m venv "$runtime_root/venv"
"$runtime_root/venv/bin/python" -m pip install --upgrade pip
"$runtime_root/venv/bin/python" -m pip install -r "$project_dir/requirements.lock.txt" -r "$project_dir/requirements-dev.txt"
"$runtime_root/venv/bin/python" -m pip freeze > "$project_dir/results/setup/python-packages.txt"
dpkg-query -W > "$project_dir/results/setup/ubuntu-packages.tsv"
bash "$project_dir/scripts/setup/build_orb_slam3.sh"
