#!/usr/bin/env bash
# Practical v1 资源监控与强制停止（每个 run 会话独立采样；超阈值只对本轮 run 发 SIGINT）。
# 用法: PRAC_RUNS="r1 r2" monitor_practical.sh [总墙钟分钟]
# 30 s 采样一次，写 runs/_monitor/monitor.csv；全部 run 结束后自动退出。
set -uo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/practical_long_range_navigation_v1"
MON="$PDIR/runs/_monitor"
mkdir -p "$MON"
CSV="$MON/monitor.csv"
if [[ ! -f "$CSV" ]]; then
  echo "ts_iso,run,pid,alive,n_threads,rss_mb,cpu_pct,sys_avail_gb,sys_used_gb,swap_mb,disk_free_gb,action" > "$CSV"
fi
RSS_CAP_MB=${RSS_CAP_MB:-8192}
THREAD_CAP=${THREAD_CAP:-24}
AVAIL_FLOOR_GB=${AVAIL_FLOOR_GB:-64}
DISK_FLOOR_GB=${DISK_FLOOR_GB:-80}
WALL_MIN=${1:-480}
T0=$(date +%s)
RUNS=${PRAC_RUNS:-}

tree_pids() {  # $1 = session leader pid
  pgrep -s "$1" 2>/dev/null || true
}

stop_session() {  # $1=pid $2=reason
  local pid="$1" reason="$2"
  # 只停止本会话（setsid 后的会话首进程），并核对命令行归属
  if ! ps -o pid=,cmd= -p "$pid" 2>/dev/null | grep -q "practical_long_range_navigation_v1/runner_practical.py"; then
    echo "$(date -Is),-,$pid,-,-,-,-,-,-,-,-,skip_not_ours:$reason" >> "$CSV"
    return
  fi
  kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null
  echo "$(date -Is),-,$pid,-,-,-,-,-,-,-,-,SIGINT:$reason" >> "$CSV"
}

while true; do
  alive_any=0
  now=$(date +%s)
  avail_gb=$(awk '/MemAvailable/{printf "%.1f", $2/1048576}' /proc/meminfo)
  used_gb=$(awk '/MemTotal/{t=$2}/MemAvailable/{a=$2}END{printf "%.1f",(t-a)/1048576}' /proc/meminfo)
  swap_mb=$(awk '/SwapTotal/{t=$2}/SwapFree/{f=$2}END{printf "%.0f",(t-f)/1024}' /proc/meminfo)
  disk_free_gb=$(df -BG --output=avail /data1 | tail -1 | tr -dc '0-9')
  for name in $RUNS; do
    pfile="$PDIR/runs/$name/launch.pid"
    [[ -f "$pfile" ]] || continue
    pid=$(cat "$pfile" 2>/dev/null || echo "")
    [[ -n "$pid" ]] || continue
    pids=$(tree_pids "$pid")
    if [[ -z "$pids" ]]; then
      echo "$(date -Is),$name,$pid,0,0,0,0,$avail_gb,$used_gb,$swap_mb,$disk_free_gb,-" >> "$CSV"
      continue
    fi
    alive_any=1
    read -r n_threads rss_kb cpu <<<"$(ps -o nlwp=,rss=,pcpu= -p $(echo "$pids" | tr '\n' ',' | sed 's/,$//') --no-headers 2>/dev/null \
        | awk '{t+=$1; r+=$2; c+=$3} END{printf "%d %.0f %.1f", t, r, c}')"
    rss_mb=$(( ${rss_kb:-0} / 1024 ))
    action="-"
    if (( rss_mb > RSS_CAP_MB )); then action="stop_rss"; fi
    if (( n_threads > THREAD_CAP )); then action="stop_threads"; fi
    echo "$(date -Is),$name,$pid,1,$n_threads,$rss_mb,$cpu,$avail_gb,$used_gb,$swap_mb,$disk_free_gb,$action" >> "$CSV"
    if [[ "$action" != "-" ]]; then stop_session "$pid" "$action"; fi
    if awk -v a="$avail_gb" -v f="$AVAIL_FLOOR_GB" 'BEGIN{exit !(a<f)}'; then
      stop_session "$pid" "sys_avail_low"; fi
    if (( disk_free_gb < DISK_FLOOR_GB )); then
      stop_session "$pid" "disk_low"; fi
  done
  if (( now - T0 > WALL_MIN * 60 )); then
    for name in $RUNS; do
      pfile="$PDIR/runs/$name/launch.pid"
      [[ -f "$pfile" ]] && stop_session "$(cat "$pfile")" "global_wall_budget"
    done
    echo "$(date -Is),-,-,-,-,-,-,-,-,-,-,global_wall_budget_reached" >> "$CSV"
    exit 0
  fi
  if (( alive_any == 0 )); then
    echo "$(date -Is),-,-,-,-,-,-,$avail_gb,$used_gb,$swap_mb,$disk_free_gb,all_runs_finished" >> "$CSV"
    exit 0
  fi
  sleep 30
done
