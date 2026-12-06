#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
project=$(cd "$here/../../../.." && pwd)
source /opt/ros/noetic/setup.bash
source "$project/openvins_ws/devel_opencv42/setup.bash" --extend
source "$project/ego_ws/devel_opencv42/setup.bash" --extend
export ROS_IP=127.0.0.1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
exec 9>"$here/../speckle-test.lock"
flock -n 9 || { echo "另一组台架测试在运行。"; exit 1; }
for port in 11368 11369; do
  [[ -z "$(ss -H -ltn "sport = :$port")" ]] || { echo "测试端口 $port 已占用。"; exit 1; }
done
for port in 11311 11331 11342 11367; do
  services=$(ROS_MASTER_URI="http://127.0.0.1:$port" timeout 3s rosservice list 2>/dev/null || true)
  if grep -Fxq /oak/start_camera <<< "$services"; then echo "端口 $port 已有 OAK 相机服务。"; exit 1; fi
done
out=$(mktemp -d "$here/run-XXXXXX")
echo "结果目录 $out"
exec > >(tee "$out/test.log") 2>&1
pid=
stop_launch() {
  if [[ -n "$pid" ]]; then kill -TERM "$pid" 2>/dev/null || true; wait "$pid" || true; pid=; fi
}
trap stop_launch EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
export ROS_MASTER_URI=http://127.0.0.1:11368
export ROS_LOG_DIR="$out/live-logs"
echo "请保持相机和两杆静止，等待 OpenVINS 初始化。"
roslaunch -p 11368 "$here/capture.launch" timing_file:="$out/openvins-timing.txt" > "$out/live.log" 2>&1 &
pid=$!
for tick in {1..20}; do
  kill -0 "$pid" 2>/dev/null || { tail -16 "$out/live.log"; exit 1; }
  if timeout 2s rosparam get /rosversion >/dev/null 2>&1; then break; fi
  sleep 0.4
done
if ! timeout 65s rostopic echo -n 1 --filter 'm.header.frame_id == "global" and m.pose.pose.position.x == m.pose.pose.position.x' /ov_msckf/odomimu > "$out/first-odom.yaml"; then
  echo "本次未收到有效定位，详情在 $out/live.log"; exit 1
fi
if ! timeout 25s rostopic echo -n 1 --noarr --filter 'm.width > 0 and m.header.frame_id == "global"' /candidate/cloud_global > "$out/first-cloud.yaml"; then
  echo "本次未收到全局点云，详情在 $out/live.log"; exit 1
fi
rosparam get /oak > "$out/oak.yaml"
[[ "$(rosparam get /oak/stereo_i_lrc_threshold)" == 5 ]]
[[ "$(rosparam get /oak/stereo_i_enable_speckle_filter)" =~ ^([Ff]alse|0)$ ]]
echo "已收到定位和全局点云。正在录制同一时段的原始消息。"
rc=0
timeout --foreground -s INT -k 8s 16s /opt/ros/noetic/lib/rosbag/record --lz4 --buffsize=128 --duration=3 \
  -O "$out/scene.bag" /oak/left/image_rect /oak/right/image_rect /oak/stereo/image_raw /oak/stereo/camera_info \
  /oak/imu/data /tf /tf_static /ov_msckf/odomimu /candidate/cloud_global > "$out/record.log" 2>&1 || rc=$?
[[ -s "$out/scene.bag" ]] || { cat "$out/record.log"; exit 1; }
if [[ "$rc" != 0 && "$rc" != 124 ]]; then cat "$out/record.log"; exit "$rc"; fi
stop_launch
/usr/bin/python3 "$here/measure.py" "$out" scene || exit 1
export ROS_MASTER_URI=http://127.0.0.1:11369
export ROS_LOG_DIR="$out/replay-logs"
echo "正在用原版 EGO 回放本次全局点云和定位。"
roslaunch -p 11369 "$out/plan.launch" > "$out/ego.log" 2>&1 &
pid=$!
for tick in {1..30}; do
  kill -0 "$pid" 2>/dev/null || { tail -16 "$out/ego.log"; exit 1; }
  if timeout 2s rosparam get /candidate_gate_test/fsm/waypoint_num >/dev/null 2>&1; then break; fi
  sleep 0.4
done
rosparam get /candidate_gate_test > "$out/ego.yaml"
# 第一次回放只给建图输入。原版预设航点模式收到规划起点后会立即规划。
timeout 40s rosbag play --delay=1 --wait-for-subscribers --prefix=/gate65_input "$out/scene.bag" \
  --topics /candidate/cloud_global /ov_msckf/odomimu > "$out/input.log" 2>&1
/usr/bin/python3 "$here/measure.py" "$out" map
# 先挂接样条订阅者，再发送同一包的真实起点，防止漏掉第一条轨迹。
timeout 35s rostopic echo -n 1 /gate65/bspline > "$out/spline.yaml" &
listener=$!
for tick in {1..20}; do
  if rostopic info /gate65/bspline 2>/dev/null | grep -q ' /rostopic_'; then break; fi
  sleep 0.25
done
timeout 20s rosbag play --delay=0.5 --wait-for-subscribers --prefix=/gate65_start "$out/scene.bag" \
  --topics /ov_msckf/odomimu > "$out/start.log" 2>&1
if ! wait "$listener"; then echo "未收到原版规划样条，请保留 $out/ego.log"; exit 1; fi
/usr/bin/python3 "$here/measure.py" "$out" final-map
stop_launch
/usr/bin/python3 "$here/measure.py" "$out" route
