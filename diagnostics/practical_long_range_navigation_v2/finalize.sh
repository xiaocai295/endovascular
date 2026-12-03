#!/usr/bin/env bash
# 收口：等 F_goal 结束（或到上限），重跑全部只读分析并生成 SHA256 清单。
set -u
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/practical_long_range_navigation_v2"
cd "$ROOT" || exit 1
source activate.sh >/dev/null 2>&1
FPID=$(cat "$PDIR/runs/F_goal/launch.pid" 2>/dev/null || echo "")
DEADLINE=$(( $(date +%s) + 3600 ))
while [ -n "$FPID" ] && [ -d "/proc/$FPID" ] && [ "$(date +%s)" -lt "$DEADLINE" ]; do
  sleep 30
done
sleep 20
python "$PDIR/analysis/entry_evidence_v2.py"   > "$PDIR/analysis/log_entry.txt" 2>&1
python "$PDIR/analysis/prefix_consistency.py" > "$PDIR/analysis/log_prefix.txt" 2>&1
python "$PDIR/analysis/summary_table.py"      > "$PDIR/analysis/log_summary.txt" 2>&1
python "$PDIR/analysis/j2_trials.py"          > "$PDIR/analysis/log_j2trials.txt" 2>&1
bash "$PDIR/make_sums.sh"                     > "$PDIR/analysis/log_sums.txt" 2>&1
echo "finalize done at $(date -Is)" >> "$PDIR/analysis/finalize.log"
