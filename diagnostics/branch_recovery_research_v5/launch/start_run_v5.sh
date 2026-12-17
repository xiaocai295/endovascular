#!/usr/bin/env bash
# 启动一个独立 V4 研究实验（独立目录/进程组/日志/STOP/守护）。
# 用法：
#   bash launch/start_run_v4.sh C3 TASK PREFIX OUTDIR MAX_NAV_STEPS MAX_WALL_MIN TAG
set -euo pipefail

INTER="${1:?INTERVENTION}"
TASK="${2:?TASK}"
PREFIX="${3:-}"
OUT="${4:?OUTDIR}"
MAXSTEP="${5:?MAX_NAV_STEPS}"
WALL="${6:?MAX_WALL_MIN}"
TAG="${7:?TAG}"

PROJ="/data1/wangtao/lerobot_training/endovascular"
RES="$PROJ/diagnostics/branch_recovery_research_v5"
source "$PROJ/activate.sh" >/dev/null 2>&1
export RESEARCH_V5_INTERVENTION="$INTER"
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
setsid nohup python "$RES/runner_v5.py" \
  --task "$TASK" --outdir "$OUT" --seed 0 \
  --max-nav-steps "$MAXSTEP" --max-wall-min "$WALL" \
  > "$RES/logs/$TAG.log" 2>&1 &
PID=$!
echo "$PID" > "$RES/logs/$TAG.pid"

# 独立守护：绑定实际 PID + 心跳年龄；超时写 STOP，不直接杀 SOFA
setsid nohup python "$RES/tools/watch_v5.py" \
  --run-dir "$OUT" --pid "$PID" --tag "$TAG" \
  --max-stall-s 1800 --grace-s 1500 \
  > "$RES/logs/$TAG.watchdog.log" 2>&1 &
echo "$!" > "$RES/logs/$TAG.watchdog.pid"
echo "started $TAG pid=$PID watchdog=$!"
