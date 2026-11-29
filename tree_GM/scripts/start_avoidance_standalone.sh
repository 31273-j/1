#!/usr/bin/env bash
set -eo pipefail
project_dir=$(cd "$(dirname "$0")/.." && pwd)
source "$project_dir/catkin_ws/devel/setup.bash"

# Keep the simulation graph separate from live sensor and flight-control nodes.
export ROS_MASTER_URI="http://127.0.0.1:${AVOIDANCE_MASTER_PORT:-11321}"
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export ROS_HOME="$project_dir/output/avoidance/standalone/ros"
export ROS_LOG_DIR="$ROS_HOME/log"
mkdir -p "$ROS_LOG_DIR"

exec roslaunch "$project_dir/launch/avoidance_standalone.launch" "$@"
