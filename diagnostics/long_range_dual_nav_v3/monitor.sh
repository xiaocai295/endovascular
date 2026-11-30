#!/usr/bin/env bash
# v3 运行健康监控（只读）：每 60 s 记录一次进程/内存/进度，进程结束后退出。
PID_FILE=""
PID="${1:-}"
LOG="/data1/wangtao/lerobot_training/endovascular/diagnostics/long_range_dual_nav_v3/health_monitor.log"
NAV="/data1/wangtao/lerobot_training/endovascular/diagnostics/long_range_dual_nav_v3/run_goal.log"
echo "=== monitor start $(date -Is) pid=$PID ===" >> "$LOG"
while kill -0 "$PID" 2>/dev/null; do
  ts=$(date -Is)
  info=$(ps -o etime=,rss=,nlwp=,pcpu= -p "$PID" 2>/dev/null | tr -s ' ')
  mem=$(awk '/MemAvailable/{printf "%.1f", $2/1048576}' /proc/meminfo)
  prog=$(grep "^\[nav " "$NAV" 2>/dev/null | tail -1 | cut -c1-140)
  echo "$ts | proc:$info | avail_mem:${mem}GiB | $prog" >> "$LOG"
  sleep 60
done
echo "=== monitor end $(date -Is) (process exited) ===" >> "$LOG"
tail -3 "$LOG"
