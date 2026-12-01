#!/usr/bin/env bash
# A2 运行状态速览（只读）
D="/data1/wangtao/lerobot_training/endovascular/diagnostics/multi_path_long_range_validation_v1"
L="$D/logs/A2_branch_137_guard.log"
printf "%s  " "$(date '+%H:%M:%S')"
if [ -f "$D/runs/A2_branch_137_guard/DONE.marker" ]; then
  printf "DONE(%s)  " "$(cat "$D/runs/A2_branch_137_guard/DONE.marker")"
fi
grep -E "^\[nav [0-9]" "$L" | tail -1 | awk '{printf "step=%s mode=%s arc=%s\n", $2, $3, $5}'
grep -E "^\[nav\]|stop_reason|^\{" "$L" | tail -1 | cut -c1-160
