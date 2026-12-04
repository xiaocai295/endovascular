#!/usr/bin/env bash
# 机制实验启动器：单进程 / 单线程 / setsid；环境变量全部在此显式固定，
# 前缀行为与 D2_goal 完全一致（PRAC_ACTUATOR=both 等），只额外挂 MECH_PLAN。
set -euo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/dual_device_bifurcation_mechanism_v1"
NAME="${1:?run name}"; PLAN="${2:?plan json}"; shift 2
TASK="$PDIR/tasks/task_A_branch_137.json"
OUT="$PDIR/runs/$NAME"
LOG="$PDIR/logs/$NAME.log"
mkdir -p "$OUT" "$PDIR/logs"
cd "$ROOT"
# shellcheck disable=SC1091
source activate.sh >/dev/null 2>&1

export PRAC_OUTDIR="$OUT"
export DISPLAY=:99
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
       NUMEXPR_NUM_THREADS=1 PYTHONUNBUFFERED=1 CUDA_VISIBLE_DEVICES=""
# ---- 与 D2_goal 逐项一致的前缀/准备协议 ----
export PRAC_ACTUATOR=both
export PRAC_CATH_EXPO=2.5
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
export MECH_PLAN="$PDIR/configs/$PLAN"

setsid nohup python "$PDIR/runner_mech.py" \
  --task "$TASK" --outdir "$OUT" --plan "$MECH_PLAN" --seed "${SEED:-0}" \
  --endgame-from 111.0842232882729 "$@" \
  > "$LOG" 2>&1 < /dev/null &
PID=$!
echo "$PID" > "$OUT/launch.pid"
echo "launched name=$NAME pid=$PID plan=$PLAN seed=${SEED:-0} log=$LOG"
