#!/usr/bin/env bash
set -eo pipefail
project_root="$(cd "$(dirname "$0")/.." && pwd)"
sim_dir="$project_root/output/simulation"

# 仿真时钟和仿真节点只在独立的本机 master 上发布，避免覆盖实机话题。
export ROS_MASTER_URI=http://127.0.0.1:11321
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export GAZEBO_MASTER_URI=http://127.0.0.1:11355
export ROS_HOME="$sim_dir/ros"
export ROS_LOG_DIR="$ROS_HOME/log"
mode="${1:-all}"
if (($#)); then shift; fi
case "$mode" in
  sitl)
    # MAVProxy 保留在当前终端，供后续手动驾驶虚拟四旋翼。
    if ! command -v sim_vehicle.py >/dev/null; then
      echo '当前环境缺少 ArduPilot 的 sim_vehicle.py。请在准备好的 SITL 环境中运行。' >&2
      exit 1
    fi
    mkdir -p "$sim_dir/sitl"
    cd "$sim_dir/sitl"
    exec sim_vehicle.py -v ArduCopter -f gazebo-iris --no-rebuild "$@"
    ;;
  all|world|fusion)
    # world 可单独在含 Gazebo Classic 和 ROS Noetic 插件的环境中运行。
    if [[ "$mode" == world ]]; then
      source /opt/ros/noetic/setup.bash
    else
      source "$project_root/openvins_ws/devel/setup.bash"
    fi
    if [[ "$mode" != fusion ]] && ! rospack find gazebo_ros >/dev/null 2>&1; then
      echo '当前环境缺少 gazebo_ros，无法打开虚拟场景。' >&2
      exit 1
    fi
    options=()
    if [[ "$mode" == world ]]; then options+=(fusion:=false); fi
    if [[ "$mode" == fusion ]]; then options+=(world:=false); fi
    mkdir -p "$ROS_LOG_DIR"
    if [[ "$mode" != fusion ]]; then
      view_options=()
      # 模型起点与观察视角使用同一个参数，避免从林中起飞却仍看着旧原点。
      for option in "$@"; do
        case "$option" in
          forest_passage:=true|forest_passage:=True|forest_passage:=1) view_options=(--forest-passage) ;;
          forest_passage:=false|forest_passage:=False|forest_passage:=0) view_options=() ;;
        esac
      done
      python3 "$project_root/sim/forest/prepare_world.py" "$sim_dir/forest.world" "${view_options[@]}"
      options+=("world_file:=$sim_dir/forest.world")
    fi
    exec roslaunch --port 11321 "$project_root/launch/fusion_sim.launch" "${options[@]}" "$@"
    ;;
  *)
    echo "用法: bash $0 {all|world|fusion|sitl} [参数]" >&2
    exit 2
    ;;
esac
