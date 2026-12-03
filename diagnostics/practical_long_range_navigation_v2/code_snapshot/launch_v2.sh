#!/usr/bin/env bash
# Practical v2 启动器：单进程、单线程、setsid 脱离工具 job 生命周期。
# 用法: launch_v2.sh <run_name> [runner 参数...]
# 环境变量全部透传（PRAC_* / J2_*）。
set -euo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/practical_long_range_navigation_v2"
NAME="$1"; shift
TASK="${PRACTICAL_TASK:-$PDIR/tasks/task_A_branch_137.json}"
OUT="$PDIR/runs/$NAME"
LOG="$PDIR/logs/$NAME.log"
mkdir -p "$OUT" "$(dirname "$LOG")"
cd "$ROOT"
# shellcheck disable=SC1091
source activate.sh >/dev/null 2>&1
export DISPLAY=:99
export PRAC_OUTDIR="$OUT"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
       NUMEXPR_NUM_THREADS=1 PYTHONUNBUFFERED=1
export CUDA_VISIBLE_DEVICES=""
setsid nohup python "$PDIR/runner_v2.py" \
  --task "$TASK" --outdir "$OUT" --seed 0 "$@" \
  > "$LOG" 2>&1 < /dev/null &
PID=$!
echo "$PID" > "$OUT/launch.pid"
echo "launched name=$NAME pid=$PID task=$TASK log=$LOG plan=${J2_PLAN:-phase}"
