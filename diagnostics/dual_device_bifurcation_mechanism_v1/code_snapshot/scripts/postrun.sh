#!/usr/bin/env bash
# 三个机制 run 结束后自动做只读后处理：前缀全字段比对 + 汇总 + 分段分解。
set -uo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/dual_device_bifurcation_mechanism_v1"
cd "$ROOT"
# shellcheck disable=SC1091
source activate.sh >/dev/null 2>&1
OUT="$PDIR/analysis/postrun.log"
: > "$OUT"
for i in $(seq 1 320); do
  n=0
  for r in R1_support_ladder R2_ablation R3_ablation2; do
    [ -f "$PDIR/runs/$r/run_nav.json" ] && n=$((n+1))
  done
  [ "$n" -eq 3 ] && break
  sleep 60
done
{
  echo "=== postrun $(date) ==="
  for r in R1_support_ladder R2_ablation R3_ablation2; do
    echo "--- prefix check $r vs D2_goal"
    python "$PDIR/scripts/prefix_fullcheck.py" \
      "diagnostics/practical_long_range_navigation_v3/runs/D2_goal" \
      "diagnostics/dual_device_bifurcation_mechanism_v1/runs/$r" 2>&1 | tail -4
  done
  echo "--- summarize"
  python "$PDIR/analysis/summarize_mech.py" 2>&1 | tail -40
  for r in R1_support_ladder R2_ablation R3_ablation2; do
    echo "--- phase decomp $r (150-300)"
    python "$PDIR/analysis/phase_decomp.py" \
      "diagnostics/dual_device_bifurcation_mechanism_v1/runs/$r" 150 300 2>&1 | tail -30
  done
} >> "$OUT" 2>&1
echo DONE >> "$OUT"
