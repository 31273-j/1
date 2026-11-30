#!/usr/bin/env bash
set -eo pipefail
project_root=$(cd "$(dirname "$0")/.." && pwd)
if [[ -z "${DISPLAY:-}" ]]; then
    echo '请在支持图形窗口的 WSL 终端或 Jetson 桌面终端运行。' >&2
    exit 1
fi
if [[ ! -f "$project_root/openvins_ws/devel/setup.bash" ]]; then
    echo '请先在当前设备编译 catkin_ws 和 openvins_ws，步骤见 docs/Windows仿真与RViz.md。' >&2
    exit 1
fi
source "$project_root/openvins_ws/devel/setup.bash"
for package in gazebo_ros rviz; do
    if ! rospack find "$package" >/dev/null 2>&1; then
        echo "当前 ROS 环境缺少 $package，步骤见 docs/Windows仿真与RViz.md。" >&2
        exit 1
    fi
done
# 原显示节点使用这份中文字体生成状态图，缺少时先报告，避免窗口打开后状态节点退出。
if [[ ! -r /usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc ]]; then
    echo '缺少中文字体 fonts-noto-cjk，步骤见 docs/Windows仿真与RViz.md。' >&2
    exit 1
fi
echo '正在启动同一轮仿真的 Gazebo、OpenVINS、EGO-Planner 和 RViz。'
# 沿用原融合入口的数据、TF、点云和路线显示，只在这个入口打开 RViz。
exec bash "$project_root/scripts/start_fusion_sim.sh" all forest_passage:=true rviz:=true "$@"
