#!/usr/bin/env bash
set -eo pipefail
project_root=$(cd "$(dirname "$0")/../.." && pwd)
source "$project_root/openvins_ws/devel/setup.bash"
bag=$(realpath "${1:?需要指定已结束录制的 takeoff.bag}")
[[ -s "$bag" && "$bag" == *.bag ]] || { echo "找不到已关闭的录包：$bag" >&2; exit 1; }
export ROS_MASTER_URI=http://127.0.0.1:11322 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
analysis=$(mktemp -d "$(dirname "$bag")/takeoff-review-XXXXXX")
exec 8>"$project_root/output/simulation/replay-11322.lock"
flock -n 8 || { echo '已有一轮起飞回放正在运行。' >&2; exit 1; }
echo "回放结果：$analysis"

for disparity in 0.5 0.0; do
  (
    out="$analysis/$disparity"
    export ROS_HOME="$out/ros" ROS_LOG_DIR="$out/ros/log" OPENVINS_UPDATE_TRACE_DIR="$out"
    mkdir -p "$ROS_LOG_DIR"
    if python3 -c 'import rosgraph, sys; sys.exit(0 if rosgraph.is_master_online() else 1)'; then
      echo "回放专用地址 11322 在使用中，详见 $out。" >&2; exit 1
    fi
    echo "开始回放：zupt_max_disparity=$disparity"
    roslaunch --port 11322 "$project_root/launch/takeoff_replay.launch" "out:=$out" "disparity:=$disparity" >"$out/launch.log" 2>&1 &
    launch_pid=$!
    finish() {
      kill -TERM "$launch_pid" 2>/dev/null || true
      wait "$launch_pid" 2>/dev/null || true
    }
    trap finish EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    # 等待估计器与记录器实际订阅。用包内第一条正时钟唤醒 ROS 仿真时间，不引入墙钟。
    python3 - "$bag" "$out" <<'PY'
import pathlib, sys, time
import rosbag, rosgraph, rospy
from rosgraph_msgs.msg import Clock
with rosbag.Bag(sys.argv[1]) as b:
    first = next((m for _, m, _ in b.read_messages(topics=['/clock']) if m.clock.to_sec() > 0), None)
    required = ['/oak/imu/data', '/oak/left/image_rect', '/oak/right/image_rect',
                '/oak/left/camera_info', '/oak/right/camera_info']
    info = b.get_type_and_topic_info().topics
    if first is None or not all(t in info and info[t].message_count for t in required):
        raise SystemExit('录包缺少仿真时钟或定位输入，不能进行可比回放')
    duration = max(1., b.get_end_time() - b.get_start_time())
out = pathlib.Path(sys.argv[2])
(out/'timeout-seconds').write_text(str(int(2 * duration + 120)))
deadline = time.monotonic() + 60
while not rosgraph.is_master_online():
    if time.monotonic() >= deadline: raise SystemExit('回放 master 未启动')
    time.sleep(.2)
rospy.init_node('takeoff_replay_sync', anonymous=True)
p = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
master = rosgraph.Master('/takeoff_replay_sync')
while time.monotonic() < deadline:
    p.publish(first)
    subs = dict(master.getSystemState()[1])
    if (all('/ov_msckf' in subs.get(t, []) for t in required[:3])
            and '/takeoff_replay_record' in subs.get('/localization/status', [])
            and (out/'estimate.bag.active').exists()):
        break
    time.sleep(.2)
else:
    raise SystemExit('定位或记录器未就绪，请查看本轮 launch.log')
PY
    # 只投送原始传感器与已录时钟。旧位姿、旧定位状态及 Gazebo 真值不会送入估计器。
    timeout -s INT "$(cat "$out/timeout-seconds")" rosbag play -q -r 0.5 --delay=1 --wait-for-subscribers "$bag" \
      --topics /clock /oak/imu/data /oak/left/image_rect /oak/right/image_rect /oak/left/camera_info /oak/right/camera_info
    sleep 1
  )
done
python3 -B "$project_root/sim/container/review_takeoff.py" "$bag" "$analysis"
