#!/usr/bin/env bash
# 启动 BSF 资源记账守护（只读，独立于对话进程生命周期）。
set -euo pipefail
PROJ="/data1/wangtao/lerobot_training/endovascular"
BSF="$PROJ/diagnostics/branch_selection_feedback_v1"
source "$PROJ/activate.sh" >/dev/null 2>&1
mkdir -p "$BSF/logs"
cd "$PROJ"
setsid nohup python "$BSF/tools/resource_ticker.py" \
  > "$BSF/logs/resource_ticker.log" 2>&1 &
PID=$!
echo "$PID" > "$BSF/logs/resource_ticker.pid"
echo "started resource_ticker pid=$PID"
