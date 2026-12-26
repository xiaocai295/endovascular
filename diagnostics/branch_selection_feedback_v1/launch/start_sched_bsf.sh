#!/usr/bin/env bash
# 启动 BSF 调度守护（独立于对话进程生命周期）。
# 用法：bash launch/start_sched_bsf.sh [MAX_PARALLEL]
set -euo pipefail
PROJ="/data1/wangtao/lerobot_training/endovascular"
BSF="$PROJ/diagnostics/branch_selection_feedback_v1"
MP="${1:-3}"
source "$PROJ/activate.sh" >/dev/null 2>&1
mkdir -p "$BSF/logs"
cd "$PROJ"
setsid nohup python "$BSF/tools/sched_bsf.py" --max-parallel "$MP" \
  > "$BSF/logs/sched_bsf.log" 2>&1 &
PID=$!
echo "$PID" > "$BSF/logs/sched_bsf.pid"
echo "started sched_bsf pid=$PID max_parallel=$MP"
