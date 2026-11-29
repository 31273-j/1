#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ $(. /etc/os-release; echo "$VERSION_ID") != 20.04 ]]; then
  echo 'This script requires Ubuntu 20.04'; exit 1
fi
sudo -v
sudo apt-get update
sudo apt-get install -y curl ca-certificates gnupg lsb-release
curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | sudo gpg --dearmor --yes -o /usr/share/keyrings/tree-gm-ros.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/tree-gm-ros.gpg] http://packages.ros.org/ros/ubuntu focal main" | sudo tee /etc/apt/sources.list.d/tree-gm-ros.list
sudo apt-get update
sudo apt-get install -y ros-noetic-desktop ros-noetic-depthai-ros python3-rosdep python3-catkin-tools build-essential cmake git libceres-dev libgoogle-glog-dev libgflags-dev libeigen3-dev libfftw3-dev
if [[ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]]; then sudo rosdep init; fi
rosdep update
source /opt/ros/noetic/setup.bash
rosdep install --from-paths catkin_ws/src --ignore-src -r -y
