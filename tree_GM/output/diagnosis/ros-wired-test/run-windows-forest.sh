#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
test_dir=$(cd "$(dirname "$0")" && pwd)
exec /usr/bin/python3 -u "$test_dir/start_windows_forest.py"
