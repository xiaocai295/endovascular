#!/usr/bin/env bash
# 统一状态机（FSM）验证启动器：与 launch_mech.sh 同一冻结配置，只把控制器换成
# FSMController（S0 正常 = 准备协议 + 常规控制；S1 = 有限协同回撤/支撑调整；
# S2 = 相位量子滚转 + 试探推进 + 唯一确认接口）。无逐分叉参数表。
set -euo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/dual_device_bifurcation_mechanism_v1"
NAME="${1:?run name}"; shift
TASK="$PDIR/tasks/${TASK_ID:-task_A_branch_137}.json"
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
export MECH_CONTROLLER=fsm
export PRAC_ACTUATOR=both
export PRAC_CATH_EXPO=2.5
# J2/J3 逐分叉表被 FSM 关闭（names=()），这里保留历史值只为让 runner 的
# JX_CFG 记录与 as-run 一致，不参与任何动作选择。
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

setsid nohup python "$PDIR/runner_mech.py" \
  --task "$TASK" --outdir "$OUT" --seed "${SEED:-0}" \
  --endgame-from 111.0842232882729 "$@" \
  > "$LOG" 2>&1 < /dev/null &
PID=$!
echo "$PID" > "$OUT/launch.pid"
echo "launched FSM name=$NAME pid=$PID seed=${SEED:-0} log=$LOG"
