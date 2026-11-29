#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source catkin_ws/devel/setup.bash
exec roslaunch launch/positioning.launch
