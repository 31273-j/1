#!/usr/bin/env bash
set -eo pipefail
# 录包工具只连接已有相机 master，独立加载 ROS，避免继承回放环境。
guide_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec env -i HOME="$HOME" USER="${USER:-nvidia}" \
  PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 \
  PYTHONNOUSERSITE=1 ROS_MASTER_URI=http://127.0.0.1:11342 ROS_IP=127.0.0.1 \
  bash --noprofile --norc -c \
  'source /opt/ros/noetic/setup.bash; exec /usr/bin/python3 "$@"' \
  guided-record "$guide_dir/record_guided.py" "$@"
