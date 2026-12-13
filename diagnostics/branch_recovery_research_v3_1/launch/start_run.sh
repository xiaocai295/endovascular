#!/usr/bin/env bash
# 启动一个独立 V3 研究实验进程（独立目录/进程组/日志/STOP/资源守护）。
# 用法：
#   bash launch/start_run.sh MODE INTERVENTION TASK PREFIX OUTDIR MAX_NAV_STEPS MAX_WALL_MIN TAG [VARIANT]
set -euo pipefail

MODE="${1:?MODE}"
INTER="${2:?INTERVENTION}"
TASK="${3:?TASK}"
PREFIX="${4:-}"
OUT="${5:?OUTDIR}"
MAXSTEP="${6:?MAX_NAV_STEPS}"
WALL="${7:?MAX_WALL_MIN}"
TAG="${8:?TAG}"
VARIANT="${9:-$MODE}"

PROJ="/data1/wangtao/lerobot_training/endovascular"
RES="$PROJ/diagnostics/branch_recovery_research_v3_1"
source "$PROJ/activate.sh" >/dev/null 2>&1
export RESEARCH_MODE="$MODE"
export RESEARCH_VARIANT="$VARIANT"
export RESEARCH_V3_INTERVENTION="$INTER"
if [ "$INTER" = "E0" ]; then
  export RESEARCH_V3_COMPAT_V2=1
else
  unset RESEARCH_V3_COMPAT_V2 || true
fi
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

# 独立 watchdog
setsid nohup python "$RES/tools/watch_research.py" \
  --run-dir "$OUT" --interval-s 60 --max-stall-s 1500 \
  --grace-s 1200 --finalize-grace-s 600 \
  > "$RES/logs/$TAG.watchdog.log" 2>&1 &
echo "$!" > "$RES/logs/$TAG.watchdog.pid"
echo "started $TAG pid=$PID watchdog=$!"
