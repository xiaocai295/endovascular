#!/usr/bin/env bash
# branch_75 单查询三臂等弧长试点：同一主干段（0–55 mm，首个真实分叉在 ~67 mm），
# 三臂在同一物理/控制器/seed 下执行，比较推进效率与壁面交互。
set -u
cd /data1/wangtao/lerobot_training/endovascular || exit 1
source activate.sh >/dev/null 2>&1

D=diagnostics/cadfr_physical_validation_v1
mkdir -p "$D/logs" "$D/results/pilot_branch75"

run_arm () {
  local arm="$1" path="$2"
  echo "[LAUNCH] $arm $(date '+%F %T')" | tee -a "$D/logs/pilot_branch75.progress"
  python "$D/scripts/run_path_arm.py" \
    --path "$path" --path-units m --arm "$arm" --seed 0 \
    --steps 90 --wall-min 55 --stop-s-mm 55.0 \
    --tag "branch75_${arm}_s0" \
    --outdir "$D/results/pilot_branch75" \
    > "$D/logs/branch75_${arm}_s0.log" 2>&1
  echo "[DONE] $arm rc=$? $(date '+%F %T')" | tee -a "$D/logs/pilot_branch75.progress"
}

run_arm coarse data/ica_paths/brain/brain_branch_75_coarse.npy
run_arm fixed  "$D/paths/brain_branch_75_fixed_ltto.npy"
run_arm cadfr  data/ica_paths/brain_ca_dfr/brain_branch_75_smoothed.npy

echo "[ALL DONE] $(date '+%F %T')" | tee -a "$D/logs/pilot_branch75.progress"
