#!/usr/bin/env bash
# 生成本轮目录下全部源码/配置/脚本的 SHA256 清单（排除 runs 内的逐子步大文件与日志）。
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")" || exit 1
OUT="SHA256SUMS.txt"
{
  find . -maxdepth 2 -type f \( -name "*.py" -o -name "*.sh" -o -name "*.json" \
       -o -name "*.md" -o -name "*.txt" -o -name "*.yaml" \) \
       -not -path "./runs/*" -not -path "./__pycache__/*" -not -name "SHA256SUMS.txt" \
       -print0 | sort -z | xargs -0 sha256sum
  echo "# ---- runs（仅关键产物，不含逐子步 CSV 与 npz）----"
  find ./runs -maxdepth 2 -type f \( -name "run_meta.json" -o -name "timing.json" \
       -o -name "prac_trace.jsonl" -o -name "checkpoints.json" \) -print0 2>/dev/null \
       | sort -z | xargs -0 -r sha256sum
  echo "# ---- 依赖的未修改上游源码（只登记哈希，未修改）----"
  sha256sum ../../diagnostics/long_range_dual_nav_v3/controller_v4.py \
           ../multi_path_long_range_validation_v1/controller_mp.py \
           ../multi_path_long_range_validation_v1/runner_mp.py \
           ../multi_path_long_range_validation_v1/branch_entry.py \
           ../brain_first_bifurcation_navigation/candidate_env/scene.py \
           ../brain_first_bifurcation_navigation/candidate_env/sofabeamadapter_v33.py \
           ../brain_first_bifurcation_navigation/candidate_env/vessel_safety_v4.py \
           ../brain_first_bifurcation_navigation/candidate_env/instrument_kinematics.py \
           2>/dev/null
  echo "# ---- 冻结任务与器械配置 ----"
  sha256sum tasks/task_A_branch_137.json ../../config/device_profile.json 2>/dev/null
} > "$OUT"
wc -l "$OUT"
