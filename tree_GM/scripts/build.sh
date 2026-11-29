#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../catkin_ws"
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
 echo 'ROS is missing: run bash scripts/install_dependencies.sh from the project root first.'; exit 1
fi
set +u
source /opt/ros/noetic/setup.bash
PYTHONNOUSERSITE=1 catkin_make -j2 -DCMAKE_BUILD_TYPE=Release
