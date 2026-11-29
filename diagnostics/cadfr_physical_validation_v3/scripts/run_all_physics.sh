#!/usr/bin/env bash
# V3 统一物理对照批量驱动：8 查询 × 4 臂 = 32 次，6 路并发，单跑 wall budget 25 min。
# 同 seed=0；每 arm 只替换参考路径输入。
set -u
cd /data1/wangtao/lerobot_training/endovascular || exit 1
source activate.sh >/dev/null 2>&1

D=diagnostics/cadfr_physical_validation_v3
mkdir -p "$D/logs" "$D/results"

run_one () {
  local q="$1" arm="$2"
  local tag="${q}_${arm}_seed0"
  if [[ -f "$D/results/${tag}.json" ]]; then
    echo "[SKIP] $tag exists" >> "$D/logs/v3_progress.log"
    return 0
  fi
  echo "[START] $tag $(date '+%F %T')" >> "$D/logs/v3_progress.log"
  python "$D/scripts/run_physics.py" \
    --query "$q" --arm "$arm" --seed 0 --steps 30 --wall-min 25 --cf 1 \
    --tag "$tag" > "$D/logs/${tag}.log" 2>&1
  echo "[DONE] $tag rc=$? $(date '+%F %T')" >> "$D/logs/v3_progress.log"
}
export -f run_one
export D

for q in Q1_b155_12 Q2_b156_18 Q3_96_22 Q4_154_18 Q5_48_26 Q6_153_26 Q7_24_26 Q8_131_26; do
  for arm in coarse fixed rule cadfr; do
    echo "$q $arm"
  done
done | xargs -P 6 -n 2 bash -c 'run_one "$0" "$1"'

echo "[ALL DONE] $(date '+%F %T')" >> "$D/logs/v3_progress.log"
