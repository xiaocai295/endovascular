#!/usr/bin/env bash
# 启动一个 BSF 实验（分岔首次选支与双器械运动反馈）。
# 父类干预固定 C1（字面标识冻结），模块由 BSF_MODULES 开关：none/G/F/GF/E。
# 显式清除 RESEARCH_PREFIX 时从初始插入真实重放；提供前缀 JSON 时局部接管。
# 用法：
#   bash launch/start_run_bsf.sh TASK OUTDIR MAX_NAV_STEPS MAX_WALL_MIN TAG [MODULES] [PREFIX_JSON]
set -euo pipefail

TASK="${1:?TASK}"
OUT="${2:?OUTDIR}"
MAXSTEP="${3:?MAX_NAV_STEPS}"
WALL="${4:?MAX_WALL_MIN}"
TAG="${5:?TAG}"
MODULES="${6:-none}"
PREFIX="${7:-}"

_abs() {
  local p="$1"
  case "$p" in
    /*) echo "$p" ;;
    *) echo "$(cd "$(dirname "$p")" 2>/dev/null && pwd)/$(basename "$p")" ;;
  esac
}
TASK="$(_abs "$TASK")"
OUT="$(_abs "$OUT")"

PROJ="/data1/wangtao/lerobot_training/endovascular"
BSF="$PROJ/diagnostics/branch_selection_feedback_v1"
source "$PROJ/activate.sh" >/dev/null 2>&1

export RESEARCH_V5_INTERVENTION="C1"
export BSF_MODULES="${MODULES^^}"
if [ -n "$PREFIX" ]; then
  export RESEARCH_PREFIX="$(_abs "$PREFIX")"
else
  unset RESEARCH_PREFIX || true
fi
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export DISPLAY=:99

mkdir -p "$BSF/logs"
if [ -e "$OUT" ] && [ -n "$(ls -A "$OUT" 2>/dev/null || true)" ]; then
  echo "refuse non-empty outdir: $OUT" >&2
  exit 2
fi

cd "$PROJ"
EXTRA=()
[ -n "$PREFIX" ] && EXTRA+=(--prefix "$PREFIX")
setsid nohup python "$BSF/runner_bsf.py" \
  --task "$TASK" --outdir "$OUT" --seed 0 \
  --max-nav-steps "$MAXSTEP" --max-wall-min "$WALL" \
  > "$BSF/logs/$TAG.log" 2>&1 &
PID=$!
echo "$PID" > "$BSF/logs/$TAG.pid"

setsid nohup python "$BSF/tools/watch_bsf.py" \
  --run-dir "$OUT" --pid "$PID" --tag "$TAG" \
  --max-stall-s 1800 --grace-s 1500 \
  > "$BSF/logs/$TAG.watchdog.log" 2>&1 &
echo "$!" > "$BSF/logs/$TAG.watchdog.pid"
echo "started $TAG pid=$PID watchdog=$! modules=${MODULES^^} prefix=${PREFIX:-none}"
