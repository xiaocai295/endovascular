#!/usr/bin/env bash
# Practical v2 资源监控与强制停止（只对本轮 run 会话发 SIGINT；全部 run 结束后自动退出）。
# 用法: PRAC_RUNS="a b" monitor_v2.sh [总墙钟分钟]
# 30 s 采样一次 → runs/_monitor/monitor.csv。
# 强制停止条件：RSS>8GB / 线程>24 / 系统可用内存<64GB / Swap>1GB / 显存>256MB /
#               磁盘<80GB / progress.json 超过 STALE_S 秒未更新 / 总墙钟超时。
set -uo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/practical_long_range_navigation_v3"
MON="$PDIR/runs/_monitor"
mkdir -p "$MON"
CSV="$MON/monitor.csv"
if [[ ! -f "$CSV" ]]; then
  echo "ts_iso,run,pid,alive,n_threads,rss_mb,cpu_pct,sys_avail_gb,sys_used_gb,swap_mb,disk_free_gb,gpu_mb,step,arc_mm,action" > "$CSV"
fi
RSS_CAP_MB=${RSS_CAP_MB:-8192}
THREAD_CAP=${THREAD_CAP:-24}
AVAIL_FLOOR_GB=${AVAIL_FLOOR_GB:-64}
DISK_FLOOR_GB=${DISK_FLOOR_GB:-80}
SWAP_CAP_MB=${SWAP_CAP_MB:-1024}
GPU_CAP_MB=${GPU_CAP_MB:-256}
STALE_S=${STALE_S:-1800}
WALL_MIN=${1:-660}
T0=$(date +%s)
PH_CAP_H=${PH_CAP_H:-24}

tree_pids() { pgrep -s "$1" 2>/dev/null || true; }

stop_session() {  # $1=pid $2=reason
  # SOFA 覆盖了 SIGINT 处理器（信号会直接终止进程并丢失归档），
  # 因此停止通道是 run 目录下的 STOP 文件：控制器在下一个控制步内干净退出并归档。
  local pid="$1" reason="$2" rdir="$3"
  if ! ps -o pid=,cmd= -p "$pid" 2>/dev/null | grep -q "practical_long_range_navigation_v3/runner_v3.py"; then
    echo "$(date -Is),-,$pid,-,-,-,-,-,-,-,-,-,-,-,skip_not_ours:$reason" >> "$CSV"
    return
  fi
  [[ -e "$rdir/STOP" ]] || : > "$rdir/STOP" 2>/dev/null || true
  local first_ts
  first_ts=$(stat -c %Y "$rdir/STOP" 2>/dev/null || date +%s)
  echo "$(date -Is),-,$pid,-,-,-,-,-,-,-,-,-,-,-,STOP_FILE:$reason" >> "$CSV"
}

gpu_mb_of() {  # $1=pid
  if command -v nvidia-smi >/dev/null 2>&1; then
    nvidia-smi --query-compute-apps=pid,used_memory --format=csv,noheader,nounits 2>/dev/null \
      | awk -F', *' -v p="$1" '$1==p{printf "%d", $2; found=1} END{if(!found) printf "0"}'
  else
    echo 0
  fi
}

while true; do
  alive_any=0
  now=$(date +%s)
  avail_gb=$(awk '/MemAvailable/{printf "%.1f", $2/1048576}' /proc/meminfo)
  used_gb=$(awk '/MemTotal/{t=$2}/MemAvailable/{a=$2}END{printf "%.1f",(t-a)/1048576}' /proc/meminfo)
  swap_mb=$(awk '/SwapTotal/{t=$2}/SwapFree/{f=$2}END{printf "%.0f",(t-f)/1024}' /proc/meminfo)
  disk_free_gb=$(df -BG --output=avail /data1 | tail -1 | tr -dc '0-9')
  for name in ${PRAC_RUNS:-}; do
    rdir="$PDIR/runs/$name"
    pfile="$rdir/launch.pid"
    [[ -f "$pfile" ]] || continue
    pid=$(cat "$pfile" 2>/dev/null || echo "")
    [[ -n "$pid" ]] || continue
    pids=$(tree_pids "$pid")
    if [[ -z "$pids" ]]; then
      echo "$(date -Is),$name,$pid,0,0,0,0,$avail_gb,$used_gb,$swap_mb,$disk_free_gb,0,-,-,-" >> "$CSV"
      continue
    fi
    alive_any=1
    read -r n_threads rss_kb cpu <<<"$(ps -o nlwp=,rss=,pcpu= -p $(echo "$pids" | tr '\n' ',' | sed 's/,$//') --no-headers 2>/dev/null \
        | awk '{t+=$1; r+=$2; c+=$3} END{printf "%d %.0f %.1f", t, r, c}')"
    rss_mb=$(( ${rss_kb:-0} / 1024 ))
    gpu_mb=$(gpu_mb_of "$pid")
    step="-"; arc="-"
    if [[ -f "$rdir/progress.json" ]]; then
      read -r step arc <<<"$(python3 - "$rdir/progress.json" <<'PY' 2>/dev/null || echo "- -"
import json,sys
try:
    d=json.load(open(sys.argv[1]))
    print(int(d.get("step",-1)), round(float(d.get("max_arc_mm",0.0)),3))
except Exception:
    print("- -")
PY
)"
      stale_s=$(( now - $(stat -c %Y "$rdir/progress.json") ))
    else
      stale_s=$(( now - T0 ))
    fi
    action="-"
    (( rss_mb > RSS_CAP_MB )) && action="stop_rss"
    (( n_threads > THREAD_CAP )) && action="stop_threads"
    (( swap_mb > SWAP_CAP_MB )) && action="stop_swap"
    (( gpu_mb > GPU_CAP_MB )) && action="stop_gpu"
    (( stale_s > STALE_S )) && action="stop_no_progress"
    echo "$(date -Is),$name,$pid,1,$n_threads,$rss_mb,$cpu,$avail_gb,$used_gb,$swap_mb,$disk_free_gb,$gpu_mb,$step,$arc,$action" >> "$CSV"
    if [[ "$action" != "-" ]]; then stop_session "$pid" "$action"; fi
    if awk -v a="$avail_gb" -v f="$AVAIL_FLOOR_GB" 'BEGIN{exit !(a<f)}'; then
      stop_session "$pid" "sys_avail_low"; fi
    if (( disk_free_gb < DISK_FLOOR_GB )); then
      stop_session "$pid" "disk_low"; fi
  done
  ph_s=0
  for name in ${PRAC_RUNS:-}; do
    pfile="$PDIR/runs/$name/launch.pid"
    [[ -f "$pfile" ]] || continue
    pv=$(cat "$pfile" 2>/dev/null || echo "")
    if [[ -n "$pv" ]] && [[ -d "/proc/$pv" ]]; then
      st_s=$(stat -c %Y "/proc/$pv" 2>/dev/null || echo "$now")
      ph_s=$(( ph_s + now - st_s ))
    fi
  done
  if (( ph_s > PH_CAP_H * 3600 )); then
    for name in ${PRAC_RUNS:-}; do
      pfile="$PDIR/runs/$name/launch.pid"
      [[ -f "$pfile" ]] && stop_session "$(cat "$pfile")" "process_hour_cap" "$PDIR/runs/$name"
    done
    echo "$(date -Is),-,-,-,-,-,-,-,-,-,-,-,-,-,process_hour_cap_reached" >> "$CSV"
  fi
  if (( now - T0 > WALL_MIN * 60 )); then
    for name in ${PRAC_RUNS:-}; do
      pfile="$PDIR/runs/$name/launch.pid"
      [[ -f "$pfile" ]] && stop_session "$(cat "$pfile")" "global_wall_budget"
    done
    echo "$(date -Is),-,-,-,-,-,-,-,-,-,-,-,-,-,global_wall_budget_reached" >> "$CSV"
    exit 0
  fi
  if (( alive_any == 0 )); then
    echo "$(date -Is),-,-,-,-,-,-,$avail_gb,$used_gb,$swap_mb,$disk_free_gb,0,-,-,all_runs_finished" >> "$CSV"
    exit 0
  fi
  sleep 30
done
