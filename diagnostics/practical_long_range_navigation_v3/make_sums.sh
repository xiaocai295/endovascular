#!/usr/bin/env bash
# 生成本轮 SHA256 清单（不进入 runs/*/safety_trace.csv 等大文件之外的历史目录）
set -u
PDIR="/data1/wangtao/lerobot_training/endovascular/diagnostics/practical_long_range_navigation_v3"
cd "$PDIR" || exit 1
{
  echo "# SHA256 manifest — practical_long_range_navigation_v3"
  echo "# generated: $(date -Is)"
  echo
  find . -type f \
    ! -name 'SHA256SUMS.txt' \
    ! -path './runs/_monitor/*' \
    -print0 | sort -z | xargs -0 sha256sum
} > SHA256SUMS.txt
echo "wrote $PDIR/SHA256SUMS.txt ($(wc -l < SHA256SUMS.txt) lines)"
