#!/usr/bin/env bash
set -eo pipefail
test_dir=$(cd "$(dirname "$0")" && pwd)
source "$test_dir/../../../openvins_ws/devel/setup.bash"
export ROS_MASTER_URI=http://192.168.77.1:11321 ROS_IP=192.168.77.1
unset ROS_HOSTNAME ROS_IPV6 ROS_NAMESPACE

# 只在直连已选中且专用端口空闲时开临时 master，避免接入或终止已有仿真。
route=$(ip -4 route get 192.168.77.2)
if [[ " $route " != *" dev eth0 "* || " $route " != *" src $ROS_IP "* ]]; then
    echo "到 Windows 的选路与有线配置不符：$route" >&2
    exit 1
fi
listeners=$(ss -H -ltn 'sport = :11321')
if [[ -n "$listeners" ]]; then
    echo '11321 已被占用。若上一个联调终端仍在等待，请直接运行 WSL 端测试。' >&2
    exit 1
fi
run_dir=$(mktemp -d "$test_dir/run-$(date +%Y%m%d-%H%M%S)-XXXXXX")
export ROS_HOME="$run_dir" ROS_LOG_DIR="$run_dir/roslog"
echo "直连选路：$route"
echo "本轮结果：$run_dir/jetson.log"
roscore -p 11321 >"$run_dir/master.log" 2>&1 &
master_pid=$!
close_master() {
    kill -TERM "$master_pid" 2>/dev/null || true
    wait "$master_pid" 2>/dev/null || true
}
trap close_master EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# 即使 ROS 在注册节点时卡住也有墙钟上限；退出时只收回本次创建的 master。
timeout --kill-after=5s 16m python3 -u "$test_dir/probe.py" jetson 2>&1 | tee "$run_dir/jetson.log"
