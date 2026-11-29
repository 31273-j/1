#!/usr/bin/env bash
set -eo pipefail
project_dir=$(cd "$(dirname "$0")/.." && pwd)
source "$project_dir/catkin_ws/devel/setup.bash"

roslaunch "$project_dir/launch/avoidance_bench.launch" &
planner_pid=$!
/usr/bin/python3 "$project_dir/catkin_ws/src/tree_gm_obstacle_view/scripts/avoidance_inputs.py" __ns:=/avoidance &
inputs_pid=$!
trap 'kill -TERM "$planner_pid" "$inputs_pid" 2>/dev/null || true; wait || true' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
wait -n
