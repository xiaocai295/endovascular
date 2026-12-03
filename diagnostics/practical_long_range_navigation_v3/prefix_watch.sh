#!/usr/bin/env bash
# 每 10 分钟把 D2_goal 与 D_p2exact 的前缀比对写入 analysis/prefix_watch.log
set -u
PDIR="/data1/wangtao/lerobot_training/endovascular/diagnostics/practical_long_range_navigation_v3"
cd /data1/wangtao/lerobot_training/endovascular || exit 1
source activate.sh >/dev/null 2>&1
while true; do
  { echo "== $(date '+%F %T')"; python "$PDIR/analysis/check_prefix.py" D2_goal 2>&1 | head -3; } >> "$PDIR/analysis/prefix_watch.log"
  sleep 600
done
