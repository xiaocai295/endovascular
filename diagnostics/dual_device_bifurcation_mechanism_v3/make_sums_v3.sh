#!/usr/bin/env bash
# v3 产物哈希清单（只读；不修改任何 run 产物）
set -euo pipefail
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$D"
OUT="SHA256SUMS.txt"
: > "$OUT"
add() { [ -f "$1" ] && sha256sum "$1" >> "$OUT" || true; }
for f in REPORT.md ASRUN_REPRODUCIBILITY_AUDIT.md BRANCH_STATE_AUDIT.md \
         OFFLINE_REEVALUATION.md OFFLINE_REGRESSION_REPORT.md \
         DATA_CORRECTION_REPORT.md WRONG_BRANCH_RECOVERY_REPORT.md \
         FULL_RANGE_NAVIGATION_REPORT.md GENERALIZATION_REPORT.md \
         METHOD_DESIGN.md FAILURE_ANALYSIS.md RESOURCE_REPORT.md \
         DECISION_LOG.md NEXT_RUN_PLAN.md GIT_STATE.md frozen_baseline.json \
         ROUND2_REPORT.md \
         launch_v3.sh launch_v31.sh launch_v32.sh launch_v33.sh; do add "$f"; done
for f in controllers/*.py runner_mech_v3.py runner_mech_v31.py runner_mech_v32.py \
         runner_mech_v33.py scripts/*.py \
         tests/*.py analysis/*.py configs/*.json tasks/*.json; do add "$f"; done
for d in runs/*/; do
  for f in run_nav.json actions.csv controller_events.jsonl \
           branch_state_trace.jsonl tal_events.json tal_episodes.json \
           control_ownership_final.json versions_v3.json versions_final_v3.json \
           resolved_config.json run_meta.json summary_v3.json \
           stop_reason.json handoff_state.json; do
    add "${d}${f}"
  done
done
for d in code_snapshot/*/; do
  for f in "$d"*; do add "$f"; done
done
echo "[sums] $(wc -l < "$OUT") entries -> $D/$OUT"
