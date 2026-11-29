#!/usr/bin/env bash
# V4：3 查询 × 4 臂 × 2 seed = 24 次，8 路并发；统一 60 步 / 75 min 墙钟预算。
set -u
cd /data1/wangtao/lerobot_training/endovascular || exit 1
source activate.sh >/dev/null 2>&1
D=diagnostics/cadfr_physical_validation_v4
M=$PWD/$D/query_manifest.json
mkdir -p "$D/results" "$D/logs"

run_one () {
  local q="$1" arm="$2" seed="$3"
  local tag="${q}_${arm}_seed${seed}"
  if [[ -f "$D/results/${tag}.json" ]]; then echo "[SKIP] $tag" >> "$D/logs/v4_progress.log"; return 0; fi
  echo "[START] $tag $(date '+%F %T')" >> "$D/logs/v4_progress.log"
  python diagnostics/cadfr_physical_validation_v3/scripts/run_physics.py \
    --query "$q" --arm "$arm" --seed "$seed" --steps 60 --wall-min 75 --cf 1 \
    --manifest "$M" --canonical-insertion 1 --tag "$tag" --outdir "$PWD/$D/results" \
    > "$D/logs/${tag}.log" 2>&1
  echo "[DONE] $tag rc=$? $(date '+%F %T')" >> "$D/logs/v4_progress.log"
}
export -f run_one
export D
export M

for q in V4_b22 V4_b131 V4_b126; do
  for arm in coarse fixed rule cadfr; do
    for s in 0 1; do
      echo "$q $arm $s"
    done
  done
done | xargs -P 8 -n 3 bash -c 'run_one "$0" "$1" "$2"'

echo "[ALL DONE] $(date '+%F %T')" >> "$D/logs/v4_progress.log"
