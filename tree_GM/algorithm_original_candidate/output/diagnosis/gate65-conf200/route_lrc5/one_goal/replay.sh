#!/usr/bin/env bash
set -eo pipefail
exec </dev/null
scene=$(cd "$(dirname "$0")" && pwd)
here=$(cd "$scene/.." && pwd)
project=$(cd "$here/../../../.." && pwd)
source /opt/ros/noetic/setup.bash
source "$project/ego_ws/devel_opencv42/setup.bash" --extend
export ROS_MASTER_URI=http://127.0.0.1:11369 ROS_IP=127.0.0.1
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
exec 9>"$scene/../after_motion_153932/replay.lock"
flock -n 9 || { echo "本包已有回放在运行。"; exit 1; }
if [[ -n "$(ss -H -ltn 'sport = :11369')" ]]; then echo "回放端口 11369 已占用。"; exit 1; fi
out=$(mktemp -d "$scene/timeline-XXXXXX")
cp "$scene/geometry.json" "$scene/plan.launch" "$out/"
export ROS_LOG_DIR="$out/ros-log"
echo "连续轨迹结果 $out"
exec > >(tee "$out/run.log") 2>&1
planner=
recorder=
stop_recorder() {
  if [[ -n "$recorder" ]]; then
    kill -INT "$recorder" 2>/dev/null || true
    wait "$recorder" || true
    recorder=
  fi
}
cleanup() {
  stop_recorder
  if [[ -n "$planner" ]]; then
    kill -TERM "$planner" 2>/dev/null || true
    wait "$planner" || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

roslaunch -p 11369 "$out/plan.launch" > "$out/ego.log" 2>&1 &
planner=$!
for tick in {1..40}; do
  kill -0 "$planner" 2>/dev/null || { tail -18 "$out/ego.log"; exit 1; }
  if timeout 2s rosparam get /candidate_gate_test/fsm/waypoint_num >/dev/null 2>&1; then break; fi
  sleep 0.25
done
rosparam get /candidate_gate_test > "$out/ego.yaml"
echo "用本次录包第 26 帧实测全局点云建图。"
timeout --foreground 60s rosbag play --delay=1 --wait-for-subscribers --prefix=/gate65_input "$scene/scene.bag" \
  --topics /candidate/cloud_global /ov_msckf/odomimu > "$out/input.log" 2>&1
/usr/bin/python3 "$here/measure.py" "$out" map

# 只订阅规划输出、原始起点输入和日志。用独立的录包接收时刻核对每次轨迹交接。
/opt/ros/noetic/lib/rosbag/record --lz4 --buffsize=32 -O "$out/events.bag" \
  /gate65/bspline /gate65_start/ov_msckf/odomimu /rosout __name:=gate_timeline_recorder \
  > "$out/recorder.log" 2>&1 &
recorder=$!
connected=false
for tick in {1..35}; do
  kill -0 "$recorder" 2>/dev/null || { cat "$out/recorder.log"; exit 1; }
  if timeout 3s rosnode info /candidate_gate_test > "$out/connections.txt" 2>/dev/null; then
    if awk '/^Connections:/{seen=1} seen && /\* topic:/{inroute=($NF=="/gate65/bspline")} seen && inroute && /\* to: \/gate_timeline_recorder/{ok=1} END{exit !ok}' "$out/connections.txt"; then
      connected=true; break
    fi
  fi
  sleep 0.2
done
if [[ "$connected" != true ]]; then echo "轨迹录包订阅未连上，尚未触发规划。"; exit 1; fi
echo "录包已接上，开始回放真实里程计；回放结束后继续观察 12 秒。"
timeout --foreground 25s rosbag play --delay=0.5 --wait-for-subscribers --prefix=/gate65_start "$scene/scene.bag" \
  --topics /ov_msckf/odomimu > "$out/start.log" 2>&1
sleep 12
/usr/bin/python3 "$here/measure.py" "$out" final-map
date +%s%N > "$out/observation-end.ns"
stop_recorder
/usr/bin/python3 - "$out/events.bag" <<'PY'
from sys import argv
import rosbag
with rosbag.Bag(argv[1]) as bag:
    count = bag.get_message_count(['/gate65/bspline'])
    print('记录到 %d 条原版规划样条。' % count)
    if not count:
        raise SystemExit('本段未发布样条，请保留日志。')
PY
echo "回放结束，结果保存在 $out"

/usr/bin/python3 "$scene/check_route.py" "$out"
