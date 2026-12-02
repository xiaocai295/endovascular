#!/usr/bin/env bash
# JX 实验资源监控：进程树 CPU/线程/RSS、系统可用内存、Swap、GPU、磁盘、步耗时。
# 只监控显式传入的 run 目录（pid 来自 runs/<name>/launch.pid），不触碰其他用户进程。
# 触发硬阈值时只向本脚本负责的 PID 发送 SIGINT（优雅停止，保留已落盘记录）。
# 用法: monitor_jx.sh <run_name> [run_name ...]
set -uo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
JX="$ROOT/diagnostics/junction_coupled_control_v1"
TS="$(date +%Y%m%d_%H%M%S)"
OUT="$JX/logs/monitor_${TS}.jsonl"
mkdir -p "$JX/logs"
echo "monitor_start ts=$TS runs=$* out=$OUT" | tee -a "$OUT"

RUNS=("$@")
STOP_ALL=0
while true; do
  avail_kb=$(awk '/MemAvailable/{print $2}' /proc/meminfo)
  swap_kb=$(awk '/SwapTotal/{t=$2} /SwapFree/{f=$2} END{print t-f}' /proc/meminfo)
  load1=$(awk '{print $1}' /proc/loadavg)
  disk_avail=$(df -BG --output=avail /data1 | tail -1 | tr -dc '0-9')
  gpu_mem=$(nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits 2>/dev/null | paste -sd, -)
  line="{\"ts\":\"$(date '+%F %T')\",\"load1\":$load1,\"avail_gb\":$((avail_kb/1024/1024)),\"swap_used_mb\":$((swap_kb/1024)),\"disk_avail_gb\":$disk_avail,\"gpu_used_mib\":\"$gpu_mem\",\"runs\":["
  first=1
  for name in "${RUNS[@]}"; do
    pidf="$JX/runs/$name/launch.pid"
    [ -r "$pidf" ] || continue
    pid=$(cat "$pidf")
    kill -0 "$pid" 2>/dev/null || continue
    read -r nlwp rss pcpu etime <<<"$(ps -o nlwp=,rss=,pcpu=,etime= -p "$pid" | awk '{print $1, $2, $3, $4}')"
    step=$(python3 - "$JX/runs/$name/progress.json" <<'PY' 2>/dev/null || true
import json,sys
try:
    d=json.load(open(sys.argv[1])); r=[x for x in d.get("records",[]) if x["step"]>=0]
    print(r[-1]["step"] if r else -1)
except Exception:
    print(-1)
PY
)
    wall=$(tail -2 "$JX/logs/$name.log" 2>/dev/null | grep -o 'wall=[ ]*[0-9.]*s' | tail -1 | tr -dc '0-9.')
    [ $first -eq 0 ] && line+=","
    first=0
    line+="{\"name\":\"$name\",\"pid\":$pid,\"threads\":${nlwp:-0},\"rss_mb\":$(( ${rss:-0} /1024 )),\"cpu_pct\":${pcpu:-0},\"etime\":\"${etime:-}\",\"step\":${step:--1},\"last_step_wall_s\":${wall:-null}}"
    # ---- 硬阈值：只停本脚本负责的 run ----
    if [ "${nlwp:-0}" -gt 8 ] || [ "$(( ${rss:-0} /1024 ))" -gt 8192 ]; then
      echo "{\"ts\":\"$(date '+%F %T')\",\"action\":\"sigint_resource_limit\",\"name\":\"$name\",\"pid\":$pid,\"threads\":$nlwp,\"rss_mb\":$(( ${rss:-0} /1024 ))}" >> "$OUT"
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  line+="]}"
  echo "$line" >> "$OUT"
  if [ "$((avail_kb/1024/1024))" -lt 64 ] || [ "$((swap_kb/1024))" -gt 512 ]; then
    echo "{\"ts\":\"$(date '+%F %T')\",\"action\":\"sigint_system_pressure\",\"avail_gb\":$((avail_kb/1024/1024)),\"swap_used_mb\":$((swap_kb/1024))}" >> "$OUT"
    for name in "${RUNS[@]}"; do
      pidf="$JX/runs/$name/launch.pid"
      [ -r "$pidf" ] && kill -INT "$(cat "$pidf")" 2>/dev/null || true
    done
    STOP_ALL=1
  fi
  [ "$STOP_ALL" -eq 1 ] && break
  sleep 30
done
