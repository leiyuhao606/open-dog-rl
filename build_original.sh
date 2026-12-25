#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"/upstream/rl_sar
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=2
export MAKEFLAGS=-j2
colcon build --merge-install --base-paths src --executor sequential --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
# Stock Jetson startup opens the wrong buses and enables motors in its constructor.
chmod a-x build/rl_sar/rl_real_d1 install/lib/rl_sar/rl_real_d1
