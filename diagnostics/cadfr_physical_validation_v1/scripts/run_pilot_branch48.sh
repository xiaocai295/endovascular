#!/usr/bin/env bash
# branch_48 单查询三臂物理执行（串行，单 worker，单线程数值库）
# 用法：bash run_pilot_branch48.sh
set -u
cd /data1/wangtao/lerobot_training/endovascular || exit 1
source activate.sh >/dev/null 2>&1

D=diagnostics/cadfr_physical_validation_v1
mkdir -p "$D/logs" "$D/results/pilot_branch48"

run_arm () {
  local arm="$1" path="$2"
  echo "[LAUNCH] $arm $(date '+%F %T')" | tee -a "$D/logs/pilot_branch48.progress"
  python "$D/scripts/run_path_arm.py" \
    --path "$path" --path-units m --arm "$arm" --seed 0 \
    --steps 150 --wall-min 80 \
    --tag "branch48_${arm}_s0" \
    --outdir "$D/results/pilot_branch48" \
    > "$D/logs/branch48_${arm}_s0.log" 2>&1
  echo "[DONE] $arm rc=$? $(date '+%F %T')" | tee -a "$D/logs/pilot_branch48.progress"
}

run_arm coarse data/ica_paths/brain/brain_branch_48_coarse.npy
run_arm fixed  "$D/paths/brain_branch_48_fixed_ltto.npy"
run_arm cadfr  data/ica_paths/brain_ca_dfr/brain_branch_48_smoothed.npy

echo "[ALL DONE] $(date '+%F %T')" | tee -a "$D/logs/pilot_branch48.progress"
