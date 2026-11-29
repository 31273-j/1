#!/usr/bin/env bash
set -euo pipefail
cd /home/nvidia/tree_GM
if kill -0 6342 2>/dev/null; then
 kill -TERM 6342
 while kill -0 6342 2>/dev/null; do sleep 2; done
fi
sed -i 's@http://packages.ros.org/ros/ubuntu@https://mirrors.tuna.tsinghua.edu.cn/ros/ubuntu@' /etc/apt/sources.list.d/tree-gm-ros.list
apt-get update
DEBIAN_FRONTEND=noninteractive apt-get install -y ros-noetic-desktop ros-noetic-depthai-ros python3-rosdep python3-catkin-tools build-essential cmake git libceres-dev libgoogle-glog-dev libgflags-dev libeigen3-dev libfftw3-dev libarmadillo-dev
if [[ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]]; then rosdep init; fi
sudo -u nvidia -H bash -c 'source /opt/ros/noetic/setup.bash; rosdep update; cd /home/nvidia/tree_GM; rosdep install --from-paths catkin_ws/src --ignore-src -r -y' || echo 'rosdep incomplete; build will report missing dependencies'
sudo -u nvidia -H bash scripts/build.sh > build.log 2>&1
