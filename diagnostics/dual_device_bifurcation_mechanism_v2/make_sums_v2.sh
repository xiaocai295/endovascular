#!/usr/bin/env bash
# v2 归档：源码快照 + 全量 SHA256
set -uo pipefail
PDIR="/data1/wangtao/lerobot_training/endovascular/diagnostics/dual_device_bifurcation_mechanism_v2"
ROOT="/data1/wangtao/lerobot_training/endovascular"
cd "$PDIR"
mkdir -p code_snapshot
for f in controllers/tal_controller.py controllers/ablation_controller.py \
         controllers/branch_state.py runner_mech_v2.py launch_v2.sh \
         scripts/monitor_v2.py analysis/rebuild_mech_summary.py \
         analysis/analyze_tal.py analysis/analyze_ablation_v2.py \
         tests/test_v2_regression.py \
         tasks/task_A_branch_137.json tasks/task_C_branch_75.json \
         configs/plan_B_smallretract.json configs/plan_D_smallretract_roll.json \
         configs/tal_J2.json configs/tal_wrongbranch.json; do
  [ -f "$f" ] || continue
  mkdir -p "code_snapshot/$(dirname "$f")"
  cp "$f" "code_snapshot/$f"
done
{
  echo "# 继承且未修改的冻结源码（sha256）"
  for f in \
    diagnostics/practical_long_range_navigation_v3/controller_v3.py \
    diagnostics/practical_long_range_navigation_v3/runner_v3.py \
    diagnostics/practical_long_range_navigation_v1/controller_practical.py \
    diagnostics/multi_path_long_range_validation_v1/runner_mp.py \
    diagnostics/multi_path_long_range_validation_v1/branch_entry.py \
    diagnostics/multi_path_long_range_validation_v1/controller_mp.py \
    diagnostics/long_range_dual_nav_v3/controller_v4.py \
    diagnostics/brain_first_bifurcation_navigation/candidate_env/scene.py \
    diagnostics/brain_first_bifurcation_navigation/candidate_env/sofabeamadapter_v33.py \
    diagnostics/brain_first_bifurcation_navigation/candidate_env/vessel_safety_v4.py \
    diagnostics/brain_first_bifurcation_navigation/candidate_env/reference_path.py \
    diagnostics/brain_first_bifurcation_navigation/candidate_env/instrument_kinematics.py \
    config/device_profile.json; do
    printf "%s  %s\n" "$(sha256sum "$ROOT/$f" | cut -d' ' -f1)" "$f"
  done
} > code_snapshot/INHERITED_SHA256.txt
{
  find . -maxdepth 2 -type f \( -name "*.md" -o -name "*.json" -o -name "*.py" -o -name "*.sh" -o -name "*.txt" -o -name "*.csv" -o -name "*.png" \) \
    ! -path "./runs/*" ! -path "./code_snapshot/*" | sort | xargs -r sha256sum
  find code_snapshot -type f | sort | xargs -r sha256sum
} > SHA256SUMS.txt
wc -l SHA256SUMS.txt
