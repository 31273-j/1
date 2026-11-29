#!/usr/bin/env bash
set -eo pipefail
project_root=$(cd "$(dirname "$0")/.." && pwd)
sim_dir="$project_root/output/simulation"
image=tree-gm-sim:noetic-copter-4.6.3
engine=(docker)
if ! docker_error=$(docker image ls --quiet --filter "reference=$image" 2>&1); then
    # 在物理终端只为 Docker 单条命令使用 sudo，Gazebo 登录凭据和日志仍属当前桌面用户。
    if [[ -t 0 && "$docker_error" == *'permission denied'* && "$docker_error" != *'operation not permitted'* ]]; then
        engine=(sudo docker)
        "${engine[@]}" image ls --quiet --filter "reference=$image" >/dev/null
    else
        echo "$docker_error" >&2
        exit 1
    fi
fi
if [[ -z "${DISPLAY:-}" ]]; then
    echo '请在 Jetson 图形桌面的终端运行，以便看到 Gazebo 树林画面。' >&2
    exit 1
fi
umask 077
mkdir -p "$sim_dir/runs" "$sim_dir/gazebo-home"
exec 9>"$sim_dir/desktop.lock"
flock -n 9 || { echo '已有一份仿真启动程序正在运行。' >&2; exit 1; }
run_dir=$(mktemp -d "$sim_dir/runs/$(date +%Y%m%d-%H%M%S)-XXXXXX")
echo "本次日志在 $run_dir"
fusion_args=(rviz:=false)
forest_passage=false
mission_enabled=true
takeoff_test=false
if [[ "${1:-}" == --record-ground ]]; then
    # 使用本轮独立目录，重复做地面测试时也能保留前一轮原始数据。
    fusion_args+=("ground_bag:=$run_dir/ground-init.bag")
    echo "本次录制 10 秒仿真时间，完成后保存到 $run_dir/ground-init.bag"
    mission_enabled=false
    shift
else
    fusion_args+=("world_file:=$run_dir/forest.world")
    if [[ "${1:-}" == --record-takeoff ]]; then
        shift
        takeoff_test=true
        # 复现旧录包时保留原起点和人工任务。
        fusion_args+=(auto_goal:=false)
        fusion_args+=("takeoff_bag:=$run_dir/takeoff.bag")
        echo "本次从起飞前录到降落，录包在 $run_dir/takeoff.bag"
    else
        forest_passage=true
        fusion_args+=(forest_passage:=true)
    fi
fi
xauth_dir=$(mktemp -d)
cookie="$xauth_dir/Xauthority"
container_name="tree-gm-sim-$(id -u)-$$"
fusion_pid= world_pid= observer_pid= mission_pid= landing_watch_pid=
cleanup() {
    trap - EXIT INT TERM
    if [[ -n "$landing_watch_pid" ]]; then kill "$landing_watch_pid" 2>/dev/null || true; fi
    if [[ -n "$observer_pid" ]]; then kill "$observer_pid" 2>/dev/null || true; fi
    if [[ -n "$mission_pid" ]]; then kill "$mission_pid" 2>/dev/null || true; fi
    if [[ -n "$world_pid" ]]; then
        "${engine[@]}" stop -t 10 "$container_name" >/dev/null 2>&1 || true
        wait "$world_pid" 2>/dev/null || true
    fi
    if [[ -n "$fusion_pid" ]]; then
        kill -TERM "$fusion_pid" 2>/dev/null || true
        wait "$fusion_pid" 2>/dev/null || true
    fi
    rm -f "$cookie"
    rmdir "$xauth_dir"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
touch "$cookie"
# 只复制当前 DISPLAY 的 X11 cookie；容器的主机名与桌面可能不同。
xauth -i nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
if [[ ! -s "$cookie" ]]; then
    echo "当前桌面没有可用于 $DISPLAY 的 X11 登录凭据。" >&2
    exit 1
fi

source "$project_root/openvins_ws/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export ROS_HOME="$sim_dir/ros"
master_online() {
    python3 -c 'import rosgraph; raise SystemExit(0 if rosgraph.is_master_online() else 1)'
}
if master_online; then
    echo '11321 已有 ROS master，请先结束上一轮仿真。' >&2
    exit 1
fi
context="$sim_dir/build-context"
plugin_archive=("$project_root"/sim/container/gazebo-plugin-*.tar.gz)
image_inputs=$(sha256sum "$project_root/sim/container/Dockerfile" "${plugin_archive[@]}" | sha256sum | cut -d' ' -f1)
cached_image_ready() {
    [[ -z "${1:-}" && -s "$sim_dir/protocol/sitl_mav.py" ]] || return 1
    local info image_id recipe previous
    info=$("${engine[@]}" image inspect --format '{{.Id}} {{with .Config.Labels}}{{index . "tree-gm.recipe"}}{{end}}' "$image" 2>/dev/null) || return 1
    read -r image_id recipe <<< "$info"
    if [[ "$recipe" == "$image_inputs" ]]; then return 0; fi
    # 兼容旧入口已成功构建的无标签镜像，校验最后一份构建记录和当时缓存的输入。
    [[ -z "$recipe" || "$recipe" == '<no value>' ]] || return 1
    cmp -s "$context/Dockerfile" "$project_root/sim/container/Dockerfile" || return 1
    cmp -s "$context/$(basename "${plugin_archive[0]}")" "${plugin_archive[0]}" || return 1
    local builds=("$sim_dir"/runs/*/build.log)
    previous=${builds[-1]}
    [[ -s "$previous" && "$previous" -nt "$context/Dockerfile" ]] &&
        grep -Fxq "Successfully built ${image_id:7:12}" "$previous" &&
        grep -Fxq "Successfully tagged $image" "$previous"
}
if cached_image_ready "$@"; then
    echo '已复用本机仿真镜像，正在启动树林。'
else
    echo '正在准备 Gazebo 和 ArduCopter 镜像。'
    mkdir -p "$context/apt-archives"
    cp "$project_root/sim/container/Dockerfile" \
       "$project_root"/sim/container/gazebo-plugin-*.tar.gz "$context/"
    # 只从上次构建日志指定的、APT 以 100 退出的中间容器读取已下载的完整 deb。
    # Docker cp 输出 tar 流，由桌面用户解包，即使用 sudo docker 也不会写出 root 所有的本机文件。
    if [[ -n "${1:-}" ]]; then
        failed_id="$1"
        [[ "$failed_id" =~ ^[0-9a-f]{12,64}$ ]] || { echo '需要构建日志中的中间容器 ID。' >&2; exit 2; }
        state=$("${engine[@]}" container inspect --format '{{.State.Status}} {{.State.ExitCode}}' "$failed_id" 2>/dev/null || true)
        if [[ "$state" == 'exited 100' ]]; then
            staging=$(mktemp -d "$run_dir/apt-XXXXXX")
            if "${engine[@]}" cp "$failed_id:/var/cache/apt/archives/." - |
                tar -xf - -C "$staging" --no-same-owner --no-same-permissions --exclude=partial; then
                find "$staging" -maxdepth 1 -type f -name '*.deb' -exec mv -f -t "$context/apt-archives" -- {} +
            else
                echo '旧容器的包缓存无法完整读取，继续使用已有缓存和软件源。' >&2
            fi
            rm -rf -- "$staging"
        else
            echo '旧中间容器不可用，继续使用已有缓存和软件源。'
        fi
    fi
    deb_count=$(find "$context/apt-archives" -maxdepth 1 -type f -name '*.deb' -printf . | wc -c)
    echo "交给 APT 复用的本地软件包数：$deb_count"
    python3 -u "$project_root/scripts/prepare_ardupilot_sources.py" 2>&1 | tee "$run_dir/source.log"
    "${engine[@]}" build --label "tree-gm.recipe=$image_inputs" -t "$image" "$context" 2>&1 | tee "$run_dir/build.log"
fi

echo '正在后台启动板端定位和规划，等待虚拟相机。'
bash "$project_root/scripts/start_fusion_sim.sh" fusion "${fusion_args[@]}" >"$run_dir/fusion.log" 2>&1 &
fusion_pid=$!
for ((n=0; n<40; n++)); do
    if master_online; then break; fi
    if ! kill -0 "$fusion_pid" 2>/dev/null; then break; fi
    sleep 0.5
done
if ! master_online; then
    tail -n 16 "$run_dir/fusion.log" >&2
    echo '仿真 ROS master 启动失败。' >&2
    exit 1
fi
echo '正在打开 Gazebo，启动虚拟相机和 SITL。按 Ctrl+C 结束本次仿真。'
# 两端通过 loopback 交换 ROS 消息；只挂载场景、启动配置和仿真输出。Mesa 用于容器画面。
"${engine[@]}" run --rm --init --name "$container_name" --network host \
    --user "$(id -u):$(id -g)" --shm-size=256m \
    -e DISPLAY -e "ROS_MASTER_URI=$ROS_MASTER_URI" -e "ROS_IP=$ROS_IP" -e GAZEBO_MASTER_URI=http://127.0.0.1:11355 \
    -e XAUTHORITY=/tmp/sim.Xauthority -e HOME=/sim-data/gazebo-home \
    -e ROS_HOME=/sim-data/gazebo-home/.ros -e GAZEBO_MODEL_DATABASE_URI= \
    -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 -e __GLX_VENDOR_LIBRARY_NAME=mesa \
    -e "SIM_RUN_DIR=/sim-data/runs/$(basename "$run_dir")" \
    -e "SIM_TAKEOFF_TEST=$takeoff_test" -e "SIM_FOREST_PASSAGE=$forest_passage" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$cookie:/tmp/sim.Xauthority:ro" \
    -v "$project_root/sim:/project/sim:ro" -v "$project_root/launch:/project/launch:ro" \
    -v "$sim_dir:/sim-data" "$image" bash /project/sim/container/run-world.sh \
    >"$run_dir/world.log" 2>&1 &
world_pid=$!
if [[ "$forest_passage" == false ]]; then
    python3 -u "$project_root/sim/container/observe.py" > >(tee "$run_dir/observations.log") 2>&1 &
    observer_pid=$!
fi
if [[ "$mission_enabled" == true ]]; then
    mission_args=()
    if [[ "$forest_passage" == true ]]; then
        echo '请看 Gazebo：虚拟飞控就绪后自动起飞，取得有效树间路线后开始前进。'
        mission_args+=(--forest-passage)
    else
        echo '起飞诊断：点击任务面板的「开始穿林」。'
    fi
    PYTHONPATH="$sim_dir/protocol:${PYTHONPATH:-}" python3 -u "$project_root/sim/container/forest_mission.py" "${mission_args[@]}" \
        > >(tee "$run_dir/mission.log") 2>&1 &
    mission_pid=$!
fi
set +e
wait_for=("$fusion_pid" "$world_pid")
if [[ "$forest_passage" == true ]]; then wait_for+=("$mission_pid"); fi
if [[ "$takeoff_test" == true ]]; then
    # 只在诊断模式等待飞控确认上锁。随后让 rosbag 正常收尾，再回放同一个已关闭的包。
    (until grep -q '· idle · 已降落并上锁' "$run_dir/mission.log"; do sleep 1; done) &
    landing_watch_pid=$!
    wait_for+=("$landing_watch_pid" "$mission_pid")
fi
wait -n "${wait_for[@]}"
status=$?
if [[ "$takeoff_test" == true && "$status" == 0 ]] && grep -q '· idle · 已降落并上锁' "$run_dir/mission.log"; then
    cleanup
    exec 9>&-
    exec bash "$project_root/sim/container/replay_takeoff.sh" "$run_dir/takeoff.bag"
fi
tail -n 12 "$run_dir/world.log" "$run_dir/fusion.log" >&2
exit "$status"
