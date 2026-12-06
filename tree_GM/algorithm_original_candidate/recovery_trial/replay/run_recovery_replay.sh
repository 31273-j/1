#!/usr/bin/env bash
set -eo pipefail
# 用干净 ROS 环境运行诊断调度器，避免继承实机工作空间及 OpenCV 路径。
replay_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec env -i HOME="$HOME" USER="${USER:-nvidia}" \
  PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 \
  PYTHONNOUSERSITE=1 bash --noprofile --norc -c \
  'source /opt/ros/noetic/setup.bash; exec /usr/bin/python3 "$@"' \
  recovery-replay "$replay_dir/replay_trial.py" "$@"
