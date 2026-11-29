#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source catkin_ws/devel/setup.bash
PYTHONNOUSERSITE=1 catkin_make --directory openvins_ws run_subscribe_msckf -j3 \
  -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O3 -DNDEBUG -g0' \
  '-DCATKIN_WHITELIST_PACKAGES=ov_core;ov_init;ov_msckf' \
  -DENABLE_ARUCO_TAGS=OFF -DDISABLE_MATPLOTLIB=ON
