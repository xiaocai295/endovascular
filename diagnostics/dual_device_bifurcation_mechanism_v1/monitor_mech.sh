#!/usr/bin/env bash
# 资源监控与异常自停（任务 §8.3）：每 30 s 采样，覆盖进程树；超阈值写 STOP 文件
# （优雅停止通道），绝不按进程名 kill，不影响其他用户进程。
set -uo pipefail
PDIR="/data1/wangtao/lerobot_training/endovascular/diagnostics/dual_device_bifurcation_mechanism_v1"
OUT="$PDIR/runs/_monitor"
mkdir -p "$OUT"
CSV="$OUT/monitor.csv"
[ -f "$CSV" ] || echo "t,run,pid,nproc,threads,rss_mb,avail_gb,swap_gb,disk_gb,step,arc,stop_reason" > "$CSV"

RSS_MAX_MB=${RSS_MAX_MB:-4096}
THREADS_MAX=${THREADS_MAX:-24}
AVAIL_MIN_GB=${AVAIL_MIN_GB:-64}
SWAP_MAX_GB=${SWAP_MAX_GB:-1}
DISK_MIN_GB=${DISK_MIN_GB:-80}
IDLE_MAX_S=${IDLE_MAX_S:-2400}

declare -A LAST_STEP LAST_T

tree_pids() {
  local root=$1 out="$1" frontier="$1" kids
  for _ in $(seq 1 6); do
    kids=$(ps -eo pid=,ppid= | awk -v f="$frontier" '
      BEGIN{n=split(f,a," ");for(i=1;i<=n;i++)want[a[i]]=1}
      want[$2]{printf "%s ",$1} ')
    [ -z "$kids" ] && break
    out="$out $kids"; frontier="$kids"
  done
  echo "$out"
}

while true; do
  t=$(date +%s)
  for d in "$PDIR"/runs/*/; do
    run=$(basename "$d")
    [ "$run" = "_monitor" ] && continue
    [ -f "$d/launch.pid" ] || continue
    pid=$(cat "$d/launch.pid" 2>/dev/null || echo "")
    [ -z "$pid" ] && continue
    if ! kill -0 "$pid" 2>/dev/null; then
      # 已退出：记录一次并跳过
      continue
    fi
    pids=$(tree_pids "$pid")
    read -r nproc threads rss_kb < <(ps -o pid=,nlwp=,rss= -p $(echo $pids | tr ' ' ',') 2>/dev/null |
      awk '{n++; th+=$2; rss+=$3} END{printf "%d %d %d\n", n+0, th+0, rss+0}')
    avail_gb=$(awk '/MemAvailable/{printf "%.1f", $2/1048576}' /proc/meminfo)
    swap_gb=$(awk '/SwapTotal|SwapFree/{a[NR]=$2} END{printf "%.2f", (a[1]-a[2])/1048576}' /proc/meminfo)
    disk_gb=$(df -BG --output=avail /data1 | tail -1 | tr -dc '0-9')
    step=""; arc=""; sreason=""
    if [ -f "$d/progress.json" ]; then
      read -r step arc sreason < <(python3 - "$d/progress.json" <<'PY'
import json,sys
try:
    d=json.load(open(sys.argv[1]))
    print(d.get("step"), round(float(d.get("max_arc_mm") or 0),3), d.get("stop_reason") or "-")
except Exception:
    print("- - -")
PY
)
    fi
    echo "$t,$run,$pid,${nproc:-0},${threads:-0},$((rss_kb/1024)),$avail_gb,$swap_gb,$disk_gb,$step,$arc,$sreason" >> "$CSV"

    # 阈值判定
    stop=""
    [ "${rss_kb:-0}" -gt $((RSS_MAX_MB*1024)) ] && stop="rss"
    [ "${threads:-0}" -gt "$THREADS_MAX" ] && stop="threads"
    awk -v a="$avail_gb" -v m="$AVAIL_MIN_GB" 'BEGIN{exit !(a<m)}' && stop="avail_mem"
    awk -v a="$swap_gb" -v m="$SWAP_MAX_GB" 'BEGIN{exit !(a>m)}' && stop="swap"
    [ "${disk_gb:-999}" -lt "$DISK_MIN_GB" ] && stop="disk"
    # 无进度检测
    prev_s=${LAST_STEP[$run]:-}
    if [ -n "$step" ] && [ "$step" != "-" ] && [ "$step" != "$prev_s" ]; then
      LAST_STEP[$run]=$step; LAST_T[$run]=$t
    else
      lt=${LAST_T[$run]:-$t}
      [ $((t-lt)) -gt "$IDLE_MAX_S" ] && stop="no_progress"
    fi
    if [ -n "$stop" ]; then
      ts=$(date +%Y-%m-%d_%H:%M:%S)
      echo "$ts STOP reason=$stop run=$run step=$step arc=$arc" >> "$OUT/stops.log"
      touch "$d/STOP"
    fi
  done
  sleep 30
done
