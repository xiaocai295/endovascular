#!/usr/bin/env bash
# 一屏状态：三条 run 的步数/弧长/目标距离/最近模式 + 资源与监控动作
set -u
PDIR="/data1/wangtao/lerobot_training/endovascular/diagnostics/practical_long_range_navigation_v2"
echo "== $(date '+%F %T') load=$(cut -d' ' -f1-3 /proc/loadavg) avail=$(awk '/MemAvailable/{printf "%.0f", $2/1048576}' /proc/meminfo)GB swap=$(awk '/SwapTotal/{t=$2}/SwapFree/{f=$2}END{printf "%.0f",(t-f)/1024}' /proc/meminfo)MB =="
for n in A_phase B_long C_ratchet; do
  p=$(cat "$PDIR/runs/$n/launch.pid" 2>/dev/null || echo "")
  alive=$(ps -o pid= -p "$p" 2>/dev/null | wc -l)
  last=$(grep -E "^\[nav [0-9]|^\{" "$PDIR/logs/$n.log" 2>/dev/null | tail -1 | cut -c1-150)
  j2=$(grep -c '"event": "trial_eval"' "$PDIR/runs/$n/j2_trace.jsonl" 2>/dev/null || echo 0)
  printf "%-10s alive=%s j2_evals=%-3s %s\n" "$n" "$alive" "$j2" "${last:-<no step>}"
done
echo "-- monitor last --"
tail -4 "$PDIR/runs/_monitor/monitor.csv" 2>/dev/null | cut -d, -f1,2,4,5,6,8,12,13,14,15
