#!/usr/bin/env bash
# JX 实验启动器：单进程、单线程、setsid 脱离工具 job 生命周期。
# 用法: launch_jx.sh <run_name> [runner_jx 额外参数...]
# 环境变量 JX_TASK 可指定任务 JSON（默认 task_A_branch_137）。
set -euo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
JX="$ROOT/diagnostics/junction_coupled_control_v1"
NAME="$1"; shift
TASK="${JX_TASK:-$JX/tasks/task_A_branch_137.json}"
OUT="$JX/runs/$NAME"
LOG="$JX/logs/$NAME.log"
mkdir -p "$OUT" "$(dirname "$LOG")"
cd "$ROOT"
# shellcheck disable=SC1091
source activate.sh >/dev/null 2>&1
export DISPLAY=:99
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
setsid nohup python diagnostics/junction_coupled_control_v1/runner_jx.py \
  --task "$TASK" --outdir "$OUT" --seed 0 --tip B "$@" \
  > "$LOG" 2>&1 < /dev/null &
PID=$!
echo "$PID" > "$OUT/launch.pid"
echo "launched name=$NAME pid=$PID task=$TASK log=$LOG"
