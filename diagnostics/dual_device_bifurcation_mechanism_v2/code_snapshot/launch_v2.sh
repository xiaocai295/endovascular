#!/usr/bin/env bash
# v2 启动器：ablation（B/D 消融）或 tal（统一恢复控制器）。
# 用法: ./launch_v2.sh <run_name> <ablation|tal> [额外 runner 参数...]
set -euo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/dual_device_bifurcation_mechanism_v2"
NAME="${1:?run name}"; MODE="${2:?ablation|tal}"; shift 2
TASK="${TASK_ID:-$PDIR/tasks/task_A_branch_137.json}"
OUT="$PDIR/runs/$NAME"; LOG="$PDIR/logs/$NAME.log"
mkdir -p "$OUT" "$PDIR/logs"
cd "$ROOT"
# shellcheck disable=SC1091
source activate.sh >/dev/null 2>&1
export PRAC_OUTDIR="$OUT" TAL_OUTDIR="$OUT"
export DISPLAY=:99 MECH_MODE="$MODE"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
       NUMEXPR_NUM_THREADS=1 PYTHONUNBUFFERED=1 CUDA_VISIBLE_DEVICES=""
# 前缀必须与 D2_goal as-run 一致（PRAC_ACTUATOR=both 是关键）
export PRAC_ACTUATOR=both PRAC_CATH_EXPO=2.5
export J2_PLAN=phase J2_HANDOVER=jam J2_MAX_STEPS=280 J2_ROLL_MAX=6 \
       J2_ROLL_RAD=1.31 J2_ROLL_OMEGA=2.5 J2_PUSH_V=1.0 J2_PUSH_STEPS=5 \
       J2_PROBE_STEPS=3 J2_KEEP_EXPO=3.2 J2_ENTER_DEPTH=2.0 J2_ENTER_STEPS=3 \
       J2_ENTER_BUDGET=24 J2_DEEP_RETRY_STEPS=26
export J3_PLAN=phase J3_HANDOVER=jam J3_JAM_MIN_DEPTH=0.25 J3_JAM_PRE_MM=0.80 \
       J3_MAX_STEPS=110 J3_ROLL_MAX=5 J3_ROLL_RAD=1.10 J3_ROLL_OMEGA=2.5 \
       J3_PUSH_V=0.9 J3_PUSH_STEPS=5 J3_ENTER_V=0.60 J3_ENTER_BUDGET=26 \
       J3_ENTER_TIMEOUT_PUSH=1 J3_ENTER_REFRESH=2 J3_RELEASE_ALL_OUTLETS=1 \
       J3_HALF_ROLL=1 J3_REQUIRE_SUSTAINED=1 J3_SUSTAINED_MM=0.12 \
       J3_CFM_TOL=0.10 J3_EVAL_TOL=0.10 J3_DEEP_DEPTH=3.50 J3_DEEP_LEAD=0.30 \
       J3_DEEP_ALIGN=45 J3_EXPO=2.5 J3_LONG_EXPO=6.0 J3_KEEP_EXPO=3.2
PLAN_ARG=()
if [ -n "${PLAN:-}" ]; then PLAN_ARG=(--plan "$PDIR/configs/$PLAN"); fi
if [ "$MODE" = "tal" ] && [ -n "${TAL_CFG:-}" ]; then
  export TAL_CFG="$PDIR/configs/$TAL_CFG"
fi
setsid nohup python "$PDIR/runner_mech_v2.py" \
  --task "$TASK" --outdir "$OUT" --seed "${SEED:-0}" \
  --endgame-from "${ENDGAME:-111.0842232882729}" "${PLAN_ARG[@]}" "$@" \
  > "$LOG" 2>&1 < /dev/null &
PID=$!
echo "$PID" > "$OUT/launch.pid"
echo "launched v2 name=$NAME pid=$PID mode=$MODE plan=${PLAN:-none} tal=${TAL_CFG:-none}"
