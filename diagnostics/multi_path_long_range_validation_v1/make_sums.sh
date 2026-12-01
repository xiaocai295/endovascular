#!/usr/bin/env bash
# 生成本目录的 SHA256 清单（代码 / 任务 / 运行产物 / 报告），不含日志与图片二进制。
set -uo pipefail
cd "$(dirname "$0")"
OUT="SHA256SUMS.txt"
{
  find . -maxdepth 2 -type f \( \
      -name "*.py" -o -name "*.sh" -o -name "*.json" -o -name "*.md" \
      -o -name "*.csv" -o -name "*.npz" -o -name "*.jsonl" \) \
    ! -path "./code_snapshot/*" \
    ! -path "./figures/*" \
    ! -name "SHA256SUMS.txt" | sort | while read -r f; do
      sha256sum "$f"
  done
  echo "# code_snapshot/"
  for f in code_snapshot/*.py code_snapshot/*.sh; do
    [ -e "$f" ] && sha256sum "$f"
  done
  echo "# key assets (read-only)"
  sha256sum ../long_range_dual_nav_v3/controller_v4.py \
            ../brain_first_bifurcation_navigation/candidate_env/vessel_safety_v4.py \
            ../brain_first_bifurcation_navigation/candidate_env/scene.py \
            ../../../repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj 2>/dev/null
} > "$OUT"
wc -l "$OUT"
