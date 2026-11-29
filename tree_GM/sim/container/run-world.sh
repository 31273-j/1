#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
cd "$SIM_RUN_DIR"
forest_passage=${SIM_FOREST_PASSAGE:-false}
view_args=()
if [[ "$forest_passage" == true ]]; then view_args+=(--forest-passage); fi
python3 /project/sim/forest/prepare_world.py "$SIM_RUN_DIR/forest.world" "${view_args[@]}"
# 只连接本机的 Gazebo 飞行动力学接口。串口零为可选的虚拟 TCP 连接，不等待地面站。
# 显式指定一倍速，供 SITL 按有效的仿真倍率计算飞控日志线程的心跳超时。
arducopter -I0 -S --speedup 1 --model gazebo-iris --sim-address=127.0.0.1 --serial0=tcp:0 \
    --defaults /opt/tree_gm/params/copter.parm,/opt/tree_gm/params/gazebo-iris.parm >sitl.log 2>&1 &
pilot_pid=$!
roslaunch --wait /project/launch/fusion_sim.launch fusion:=false "world_file:=$SIM_RUN_DIR/forest.world" \
    "forest_passage:=$forest_passage" &
world_pid=$!
truth_pid=
if [[ "${SIM_TAKEOFF_TEST:-false}" == true ]]; then
    python3 /project/sim/container/takeoff_truth.py &
    truth_pid=$!
fi
cleanup() {
    trap - EXIT INT TERM
    kill -TERM "$world_pid" "$pilot_pid" 2>/dev/null || true
    if [[ -n "$truth_pid" ]]; then kill -TERM "$truth_pid" 2>/dev/null || true; fi
    wait "$world_pid" "$pilot_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
wait -n "$world_pid" "$pilot_pid"
