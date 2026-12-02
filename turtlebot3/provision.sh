#!/bin/bash
set -eo pipefail

root=$(cd -- "$(dirname -- "$0")" && pwd)
apt-get update
apt-get install -y --no-install-recommends \
    ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-navigation2 \
    ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-gz-transport-vendor \
    cmake g++ make python3-numpy python3-venv python3-yaml

venv=${RAIO_VENV:-$root/.venv}
python3 -m venv --system-site-packages "$venv"
"$venv/bin/python" -m pip install raio-py==0.2.0
