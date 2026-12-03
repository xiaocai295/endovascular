#!/usr/bin/env bash
# 启动/重启本轮 monitor（幂等：先停旧的 monitor_v2.sh 再起新的）
set -u
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/practical_long_range_navigation_v2"
pkill -f "practical_long_range_navigation_v2/monitor_v2.sh" 2>/dev/null
sleep 1
rm -rf "$PDIR/runs/_monitor"
mkdir -p "$PDIR/runs/_monitor" "$PDIR/logs"
export PRAC_RUNS="${PRAC_RUNS:-A_phase B_long C_ratchet}"
setsid nohup bash "$PDIR/monitor_v2.sh" "${1:-620}" \
  > "$PDIR/logs/monitor_v2.log" 2>&1 < /dev/null &
sleep 2
echo "monitor started runs=[$PRAC_RUNS] pid=$(pgrep -f 'practical_long_range_navigation_v2/monitor_v2.sh' | head -1)"
