#!/usr/bin/env bash
# branch_37 A1/A2/B audit reproduction (no SAC, no physics changes)
set -euo pipefail

ROOT=/data1/wangtao/lerobot_training/endovascular
DIAG="$ROOT/diagnostics/branch37_20261122"
cd "$ROOT"
source activate.sh

echo "[0] frozen hashes"
sha256sum -c "$DIAG/frozen_sha256.txt"

echo "[1] A1 initial roll repeat probe (MP x2, non-MP x2)"
python "$DIAG/probe_initial_roll.py"

echo "[2] A0 baseline (scripted privileged controller, NOT SAC; 140 steps)"
python -u scripted_solvability_diag.py --branch brain_branch_37 \
  --max-steps 140 --max-wall-min 34 --log-extra --out /tmp/a37_full.json

echo "[3] offline topology / projection audit"
python "$DIAG/audit_a0.py"

echo "[4] paired MP/non-MP short test (fixed actions, stall stop; NOT SAC)"
python -u "$DIAG/compare_mp.py"

echo "[5] regenerate deliverables (trajectories.npz, events.json, paired_results.csv, figures/)"
python "$DIAG/make_deliverables.py"

echo "done. A2 (SAC) and B are intentionally NOT run: A1 reproducibility failed."
