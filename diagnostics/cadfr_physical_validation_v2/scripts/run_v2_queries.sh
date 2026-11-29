#!/usr/bin/env bash
# V2 局部短查询：3 个冻结查询 × 3 臂（Coarse / CA-DFR / Fixed-LTTO）
# Rule-based 臂未纳入：观测上下文无法从既有产物忠实重建（见报告）
set -u
cd /data1/wangtao/lerobot_training/endovascular || exit 1
source activate.sh >/dev/null 2>&1

D=diagnostics/cadfr_physical_validation_v2
mkdir -p "$D/logs" "$D/results"

run_one () {
  local q="$1" branch="$2" s0="$3" s1="$4" arm="$5"
  echo "[LAUNCH] $q $arm $(date '+%F %T')" | tee -a "$D/logs/v2_progress.log"
  python "$D/scripts/run_query_arm.py" \
    --branch "$branch" --arm "$arm" --s0 "$s0" --s1 "$s1" \
    --seed 0 --steps 32 --wall-min 22 --cf 1 \
    --tag "${q}_${arm}" \
    > "$D/logs/${q}_${arm}.log" 2>&1
  echo "[DONE] $q $arm rc=$? $(date '+%F %T')" | tee -a "$D/logs/v2_progress.log"
}

for arm in coarse cadfr fixed; do run_one Q1_b126_hc brain_branch_126 10 30 $arm; done
for arm in coarse cadfr fixed; do run_one Q2_b22_bif brain_branch_22 50 70 $arm; done
for arm in coarse cadfr fixed; do run_one Q3_b0_narrow brain_branch_0 104 124 $arm; done

echo "[ALL DONE] $(date '+%F %T')" | tee -a "$D/logs/v2_progress.log"
