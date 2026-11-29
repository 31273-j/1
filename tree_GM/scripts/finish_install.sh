#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
# Wait for the currently authorized dependency installer.
while kill -0 4967 2>/dev/null; do sleep 5; done
for pkg in ros-noetic-desktop ros-noetic-depthai-ros libceres-dev; do
  test "$(dpkg-query -W -f='${Status}' "$pkg" 2>/dev/null)" = 'install ok installed' || { echo "Dependency installation incomplete: $pkg. See install.log"; exit 1; }
done
bash scripts/build.sh
