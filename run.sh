#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=81 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p logs
mode=${1:-replay}
case $mode in
  replay) ;;
  sensors|pad|stand_check|live)
    exec 9>logs/board.lock
    flock -n 9 || exit 3
    if systemctl is-active --quiet open-dog-monitor@sunrise.service || systemctl --user is-active --quiet dmgo-gamepad.service ||
       pgrep -x dmgo_control_no >/dev/null || pgrep -f '[/]dmgo_pad.py --control' >/dev/null || fuser /dev/ttyACM0 >/dev/null 2>&1;then
      echo 'Device busy. Existing control owner must be stopped first.' >&2; exit 3
    fi ;;
  *) exit 2;;
esac
(cd upstream/rl_sar && sha256sum -c ../../d1.sha256)
exec ./adapter-build/d1_s100 "$mode" "logs/$mode.csv"
