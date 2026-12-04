#!/usr/bin/env bash
# 条件启动：等 R1 结束（并发降到 2）→ 5 步 FSM 冒烟 → 前缀全字段校验 → 通过才启动正式 FSM run。
# 目的：在不超并发上限的前提下自动衔接，并且在冒烟未通过时坚决不启动长时间运行。
set -uo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/dual_device_bifurcation_mechanism_v1"
LOG="$PDIR/logs/fsm_autolaunch.log"
: > "$LOG"
cd "$ROOT"
# shellcheck disable=SC1091
source activate.sh >/dev/null 2>&1

echo "[$(date)] waiting for R1_support_ladder to finish" >> "$LOG"
for _ in $(seq 1 300); do
  [ -f "$PDIR/runs/R1_support_ladder/run_nav.json" ] && break
  sleep 60
done
echo "[$(date)] R1 done (or timeout); launching FSM smoke" >> "$LOG"

cd "$PDIR"
./launch_fsm.sh fsm_smoke --max-nav-steps 6 --max-wall-min 40 >> "$LOG" 2>&1
for _ in $(seq 1 40); do
  [ -f "$PDIR/runs/fsm_smoke/run_nav.json" ] && break
  sleep 30
done
cd "$ROOT"
python "$PDIR/scripts/prefix_fullcheck.py" \
  "diagnostics/practical_long_range_navigation_v3/runs/D2_goal" \
  "diagnostics/dual_device_bifurcation_mechanism_v1/runs/fsm_smoke" \
  >> "$PDIR/analysis/fsm_smoke_check.log" 2>&1
tail -4 "$PDIR/analysis/fsm_smoke_check.log" >> "$LOG"

if grep -q "first_divergence = None" "$PDIR/analysis/fsm_smoke_check.log"; then
  echo "[$(date)] smoke prefix OK → launching FSM_b137 (270 min)" >> "$LOG"
  cd "$PDIR"
  ./launch_fsm.sh FSM_b137 --max-nav-steps 300 --max-wall-min 270 >> "$LOG" 2>&1
else
  echo "[$(date)] SMOKE_FAIL → FSM_b137 NOT launched" >> "$LOG"
fi
echo "[$(date)] autolaunch done" >> "$LOG"
