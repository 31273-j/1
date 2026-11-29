#!/usr/bin/env bash
set -eo pipefail
project_dir="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/noetic/setup.bash
exec roslaunch depthai_ros_driver camera.launch camera_model:=OAK-D-PRO params_file:="$project_dir/config/oak_test.yaml" "$@"
