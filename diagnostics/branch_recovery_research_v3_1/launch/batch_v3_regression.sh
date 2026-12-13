#!/usr/bin/env bash
# V3 回归批次：A 状态、b49-B、b131-J、b137/b75 成功路径、b22/b116 无前缀全程。
# 全部使用 E1（已验证的最小方法）；参数在批次前固定。
set -euo pipefail
PROJ="/data1/wangtao/lerobot_training/endovascular"
RES="$PROJ/diagnostics/branch_recovery_research_v3"
UNI="$PROJ/diagnostics/unified_long_range_navigation_v1"
T() { echo "$UNI/tasks/task_branch_$1.json"; }
P() { echo "$RES/prefixes/$1.json"; }
OUT="$RES/results"

launch() {
  local tag="$1" task="$2" prefix="$3" steps="$4"
  bash "$RES/launch/start_run.sh" M2R E1 "$task" "$prefix" \
    "$OUT/$tag" "$steps" 720 "$tag" M2R
}

launch v3_reg_b116_A  "$(T 116)" "$(P b116_A_s195)" 355
launch v3_reg_b22_A   "$(T 22)"  "$(P b22_A_s265)"  425
launch v3_reg_b49_B   "$(T 49)"  "$(P b49_B_s140)"  300
launch v3_reg_b131_J  "$(T 131)" "$(P b131_J_s200)" 360
launch v3_full_b137   "$(T 137)" ""                 450
launch v3_full_b75    "$(T 75)"  ""                 470
launch v3_full_b22    "$(T 22)"  ""                 500
launch v3_full_b116   "$(T 116)" ""                 500

# 资源采样（独立）
cd "$PROJ"
source activate.sh >/dev/null 2>&1
setsid nohup python "$RES/tools/resource_monitor.py" --root "$OUT" \
  --interval-s 60 --out "$RES/results/resource_samples_v3_reg.csv" \
  > "$RES/logs/resource_monitor_v3_reg.log" 2>&1 &
echo "resource_monitor pid=$!"
