#!/usr/bin/env bash
# 启动一个"无前缀 C1 基线"长程诊断实验（用于 b22/b116/b137 无前缀验证）。
# 复用冻结的 C1 入口 runner_v5.py 与守护 watch_v5.py（只读），只把日志/结果落到 R1 目录。
# 干预固定 C1，显式清除 RESEARCH_PREFIX，保证从初始插入真实重放，不接管历史动作。
# 用法：
#   bash launch/start_run_c1_nopfx.sh TASK OUTDIR MAX_NAV_STEPS MAX_WALL_MIN TAG
set -euo pipefail

TASK="${1:?TASK}"
OUT="${2:?OUTDIR}"
MAXSTEP="${3:?MAX_NAV_STEPS}"
WALL="${4:?MAX_WALL_MIN}"
TAG="${5:?TAG}"

# 解析为绝对路径：runner/watchdog 会在 cd 到工程根后使用，相对路径会错位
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
C1="$PROJ/diagnostics/branch_recovery_research_c1"
R1="$PROJ/diagnostics/branch_recovery_research_r1"
source "$PROJ/activate.sh" >/dev/null 2>&1

# 本脚本只承载 C1 基线（不包装成 R1 结果）；干预强制 C1
export RESEARCH_V5_INTERVENTION="C1"
# 无前缀：显式清除，防止自动接管历史动作
unset RESEARCH_PREFIX || true
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export DISPLAY=:99

mkdir -p "$R1/logs"
if [ -e "$OUT" ] && [ -n "$(ls -A "$OUT" 2>/dev/null || true)" ]; then
  echo "refuse non-empty outdir: $OUT" >&2
  exit 2
fi

cd "$PROJ"
setsid nohup python "$C1/runner_v5.py" \
  --task "$TASK" --outdir "$OUT" --seed 0 \
  --max-nav-steps "$MAXSTEP" --max-wall-min "$WALL" \
  > "$R1/logs/$TAG.log" 2>&1 &
PID=$!
echo "$PID" > "$R1/logs/$TAG.pid"

# 独立守护：绑定实际 PID + 心跳年龄；超时写 STOP，不直接杀 SOFA
setsid nohup python "$C1/tools/watch_v5.py" \
  --run-dir "$OUT" --pid "$PID" --tag "$TAG" \
  --max-stall-s 1800 --grace-s 1500 \
  > "$R1/logs/$TAG.watchdog.log" 2>&1 &
echo "$!" > "$R1/logs/$TAG.watchdog.pid"
echo "started $TAG pid=$PID watchdog=$!"
