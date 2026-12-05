#!/usr/bin/env bash
# v3.1 启动器：与 launch_v3.sh 相同，仅 runner 换为 runner_mech_v31.py
# （v3.1 = v3 的单因素变体，仅 exit_adjust_mode=cath_support）
# 用法: ./launch_v31.sh <run_name> <tal|handoff> <tal_cfg.json> [额外 runner 参数...]
set -euo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/dual_device_bifurcation_mechanism_v3"
NAME="${1:?run name}"; MODE="${2:?tal|handoff}"; CFG="${3:?tal cfg json}"; shift 3
TASK="${TASK_ID:-$PDIR/tasks/task_A_branch_137.json}"
OUT="$PDIR/runs/$NAME"; LOG="$PDIR/logs/$NAME.log"
mkdir -p "$OUT" "$PDIR/logs"
cd "$ROOT"
# shellcheck disable=SC1091
source activate.sh >/dev/null 2>&1
export PRAC_OUTDIR="$OUT" TAL_OUTDIR="$OUT"
export DISPLAY="${DISPLAY:-:99}" MECH_MODE="$MODE" V3_TASK="$TASK"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
       NUMEXPR_NUM_THREADS=1 PYTHONUNBUFFERED=1 CUDA_VISIBLE_DEVICES=""
export PRAC_ACTUATOR=both PRAC_CATH_EXPO=2.5
export TAL_CFG="$PDIR/configs/$CFG"
if [ "$MODE" = "handoff" ]; then
  : "${V3_REPLAY_RUN:?handoff 模式必须给出 V3_REPLAY_RUN}"
  export V3_REPLAY_RUN V3_REPLAY_TOL_MM="${V3_REPLAY_TOL_MM:-0.05}"
fi
[ -n "${EXTRA_ENV:-}" ] && export $(echo "$EXTRA_ENV")
setsid nohup python "$PDIR/runner_mech_v31.py" \
  --task "$TASK" --outdir "$OUT" --seed "${SEED:-0}" \
  --max-nav-steps "${MAX_STEPS:-320}" --max-wall-min "${MAX_WALL_MIN:-520}" \
  --endgame-from "${ENDGAME:-111.0842232882729}" "$@" \
  > "$LOG" 2>&1 < /dev/null &
PID=$!
echo "$PID" > "$OUT/launch.pid"
echo "launched v31 name=$NAME pid=$PID mode=$MODE cfg=$CFG out=$OUT"
