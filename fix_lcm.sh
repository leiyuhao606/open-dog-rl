#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
cd upstream/rl_sar/src/rl_sar
test -f CMakeLists.txt.orig || cp CMakeLists.txt CMakeLists.txt.orig
python3 - <<'PY'
from pathlib import Path
p=Path('CMakeLists.txt')
s=Path('CMakeLists.txt.orig').read_text()
start=s.index('target_link_libraries(rl_real_d1\n')
end=s.index('target_include_directories(rl_real_d1', start)
assert s[start:end].count('${UNITREE_A1_LIBS}')==1
p.write_text(s[:start]+s[start:end].replace('${UNITREE_A1_LIBS}','Threads::Threads')+s[end:])
PY
cd ../../../..
bash build_original.sh
