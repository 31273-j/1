#!/usr/bin/env bash
set -eo pipefail
project_dir=$(cd "$(dirname "$0")/.." && pwd)
source "$project_dir/catkin_ws/devel/setup.bash"
export ROS_LOG_DIR="$project_dir/output/avoidance/obstacle-view-ros"
mkdir -p "$ROS_LOG_DIR"
exec roslaunch "$project_dir/launch/obstacle_view.launch" "$@"
