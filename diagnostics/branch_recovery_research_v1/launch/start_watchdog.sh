#!/usr/bin/env bash
# 为一个研究运行启动独立 watchdog（身份三重校验，不误杀其他进程）。
# 用法：bash launch/start_watchdog.sh OUTDIR TAG
set -euo pipefail
OUT="${1:?OUTDIR}"
TAG="${2:?TAG}"
PROJ="/data1/wangtao/lerobot_training/endovascular"
RES="$PROJ/diagnostics/branch_recovery_research_v1"
source "$PROJ/activate.sh" >/dev/null 2>&1
mkdir -p "$RES/logs"
setsid nohup python "$RES/tools/watch_research.py" \
  --run-dir "$OUT" --interval-s 60 --max-stall-s 1500 \
  --grace-s 1200 --finalize-grace-s 600 \
  > "$RES/logs/$TAG.watchdog.log" 2>&1 &
echo "$!" > "$RES/logs/$TAG.watchdog.pid"
echo "watchdog $TAG pid=$!"
