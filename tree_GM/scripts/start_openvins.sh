#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source openvins_ws/devel/setup.bash
exec roslaunch launch/openvins.launch "$@"
