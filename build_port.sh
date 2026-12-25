#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
(cd upstream/rl_sar && sha256sum -c ../../d1.sha256)
python3 port/generate.py
cmake -S port -B adapter-build -DCMAKE_BUILD_TYPE=Release
cmake --build adapter-build --parallel 2
ldd adapter-build/d1_s100
