#!/usr/bin/env bash
set -eo pipefail
project_dir=$(cd "$(dirname "$0")/.." && pwd)
source "$project_dir/catkin_ws/devel/setup.bash"
if ! rospack find foxglove_bridge >/dev/null 2>&1; then
  echo '缺少 ROS 桥接组件。请在板子终端安装后重试。' >&2
  echo 'sudo apt install ros-noetic-foxglove-bridge' >&2
  exit 2
fi
export ROS_LOG_DIR="$project_dir/output/avoidance/obstacle-view-ros"
mkdir -p "$ROS_LOG_DIR"
exec roslaunch "$project_dir/launch/obstacle_remote.launch" "$@"
