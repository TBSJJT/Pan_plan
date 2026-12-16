#!/usr/bin/env bash
# Project-local dependencies on WSL Ubuntu 22.04 amd64 with existing ROS 2 Humble.
set -eo pipefail
cd "$(dirname "$0")/../.."
root=$PWD
source /opt/ros/humble/setup.bash
mkdir -p build/p1-check/debs
(
 cd build/p1-check/debs
 opts=(-o Acquire::Retries=1 -o Acquire::https::Timeout=10)
 if [[ "${P1_DIRECT:-0}" == 1 ]]; then opts+=(-o Acquire::https::Proxy=DIRECT); fi
 work=$(mktemp -d "$PWD/download.XXXXXX")
 cd "$work"
 apt-get "${opts[@]}" download ros-humble-{usb-cam,apriltag,apriltag-ros,apriltag-msgs,image-proc,tracetools-image-pipeline}
 for f in *.deb; do dpkg-deb -x "$f" ../local; done
)
cd "$root"
colcon build --symlink-install --packages-select gt_vision
source tools/p1/env.sh
python3 tools/p1/vision_smoke.py
