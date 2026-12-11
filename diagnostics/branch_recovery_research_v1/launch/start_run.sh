#!/usr/bin/env bash
# 启动一个独立研究实验进程（独立目录/进程组/日志/STOP/资源守护）。
# 用法：
#   bash launch/start_run.sh MODE TASK PREFIX OUTDIR MAX_NAV_STEPS MAX_WALL_MIN TAG
set -euo pipefail

MODE="${1:?MODE}"
TASK="${2:?TASK}"
PREFIX="${3:-}"
OUT="${4:?OUTDIR}"
MAXSTEP="${5:?MAX_NAV_STEPS}"
WALL="${6:?MAX_WALL_MIN}"
TAG="${7:?TAG}"

PROJ="/data1/wangtao/lerobot_training/endovascular"
RES="$PROJ/diagnostics/branch_recovery_research_v1"
source "$PROJ/activate.sh" >/dev/null 2>&1
export RESEARCH_MODE="$MODE"
if [ -n "$PREFIX" ]; then
  export RESEARCH_PREFIX="$PREFIX"
else
  unset RESEARCH_PREFIX || true
fi
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export DISPLAY=:99
mkdir -p "$RES/logs"
if [ -e "$OUT" ] && [ -n "$(ls -A "$OUT" 2>/dev/null || true)" ]; then
  echo "refuse non-empty outdir: $OUT" >&2
  exit 2
fi
cd "$PROJ"
setsid nohup python "$RES/runner_research.py" \
  --task "$TASK" --outdir "$OUT" --seed 0 \
  --max-nav-steps "$MAXSTEP" --max-wall-min "$WALL" \
  > "$RES/logs/$TAG.log" 2>&1 &
PID=$!
echo "$PID" > "$RES/logs/$TAG.pid"
echo "started $TAG mode=$MODE pid=$PID out=$OUT"
