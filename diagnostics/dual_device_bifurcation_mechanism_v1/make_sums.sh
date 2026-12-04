#!/usr/bin/env bash
# 归档：拷贝源码快照 + 生成 SHA256SUMS.txt。
set -uo pipefail
PDIR="/data1/wangtao/lerobot_training/endovascular/diagnostics/dual_device_bifurcation_mechanism_v1"
ROOT="/data1/wangtao/lerobot_training/endovascular"
cd "$PDIR"
mkdir -p code_snapshot
for f in controllers/mech_controller.py controllers/fsm_controller.py \
         runner_mech.py launch_mech.sh launch_fsm.sh monitor_mech.sh \
         tasks/task_A_branch_137.json \
         configs/plan_support_ladder.json configs/plan_ablation.json configs/plan_ablation2.json \
         analysis/geometry_audit.py analysis/entry_eval.py analysis/mech_metrics.py \
         analysis/phase_decomp.py analysis/summarize_mech.py analysis/transmission_profile.py \
         scripts/freeze_baseline.py scripts/prefix_fullcheck.py scripts/postrun.sh \
         scripts/launch_fsm_when_ready.sh tests/test_fsm_offline.py; do
  mkdir -p "code_snapshot/$(dirname "$f")"
  cp "$f" "code_snapshot/$f"
done
# 被继承（未修改）的冻结源码指纹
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
  echo "# 本轮 as-run 代码版本说明"
  echo
  echo "- R1_support_ladder / R2_ablation / R3_ablation2 运行时加载的 mech_controller.py"
  echo "  缺少段步数硬上限（done() 首行 left<=0）。归档版本已修复；差异仅此一行分支。"
  echo "  影响见 FAILURE_ANALYSIS.md §2.1（R2 seg3 实跑 54 步 / 设计 6 步）。"
  echo "- FSM_b137 / fsm_smoke 使用 fsm_controller.py（不含段执行器），与归档版本一致。"
  echo "- controller_v3.py 等继承模块未修改（见 INHERITED_SHA256.txt）。"
} > code_snapshot/ASRUN_NOTE.md

# 全量校验和（排除 runs 内的大文件与 logs）
{
  find . -maxdepth 2 -type f \( -name "*.md" -o -name "*.json" -o -name "*.py" -o -name "*.sh" -o -name "*.txt" -o -name "*.csv" -o -name "*.png" \) \
    ! -path "./runs/*" ! -path "./code_snapshot/*" | sort | xargs -r sha256sum
  find code_snapshot -type f | sort | xargs -r sha256sum
} > SHA256SUMS.txt
wc -l SHA256SUMS.txt
