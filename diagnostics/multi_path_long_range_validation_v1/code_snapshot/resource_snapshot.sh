#!/usr/bin/env bash
# 资源快照（只读）：CPU 负载、内存、本账号 SOFA 进程、GPU 占用。
# 不杀死、不修改任何进程。
set -uo pipefail
OUT="${1:-/dev/stdout}"
{
  echo "== time =="; date '+%F %T %Z'
  echo "== uptime/load =="; uptime
  echo "== nproc =="; nproc
  echo "== memory =="; free -m | head -3
  echo "== my sofa/runner processes =="
  ps -u "$(id -un)" -o pid,ppid,nlwp,pcpu,pmem,rss,etime,args --sort=-pcpu \
    | grep -E "runner_mp.py|runSofa|sofa" | grep -v grep || echo "(none)"
  echo "== top 8 cpu processes (all users, read-only) =="
  ps -eo pid,user,nlwp,pcpu,pmem,rss,args --sort=-pcpu | head -9
  echo "== gpu =="
  nvidia-smi --query-gpu=index,name,memory.used,memory.total,utilization.gpu \
    --format=csv,noheader 2>/dev/null || echo "(nvidia-smi unavailable)"
} | tee "$OUT"
