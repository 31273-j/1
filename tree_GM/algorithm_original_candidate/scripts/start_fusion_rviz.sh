#!/usr/bin/env bash
set -eo pipefail

candidate_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# 隔离旧工作空间环境，避免同名 ROS 包误选带补丁的可执行文件。
if [[ "${1:-}" != "--candidate-clean-env" ]]; then
  candidate_env=(HOME="$HOME" USER="${USER:-nvidia}" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LANG="${LANG:-C.UTF-8}")
  for candidate_key in DISPLAY XAUTHORITY XDG_RUNTIME_DIR DBUS_SESSION_BUS_ADDRESS; do
    if [[ -n "${!candidate_key:-}" ]]; then
      candidate_env+=("$candidate_key=${!candidate_key}")
    fi
  done
  exec /usr/bin/env -i "${candidate_env[@]}" /bin/bash --noprofile --norc "$0" --candidate-clean-env "$@"
fi
shift

source /opt/ros/noetic/setup.bash
source "$candidate_root/openvins_ws/devel_opencv42/setup.bash" --extend
source "$candidate_root/ego_ws/devel_opencv42/setup.bash" --extend

# 单独使用候选 ROS master；日志和缓存留在板端候选目录。
export ROS_MASTER_URI=http://127.0.0.1:11331
export ROS_IP=127.0.0.1
export ROS_HOME="$candidate_root/output/live-fusion/ros-home"
export ROS_LOG_DIR="$candidate_root/output/live-fusion/ros-log"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"

exec roslaunch --port 11331 "$candidate_root/launch/fusion_live_rviz.launch" "$@"
