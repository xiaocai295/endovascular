#!/usr/bin/env bash
# V3.1 / E1b 批次：把前向权限（安全+观测完整+未被真实捕获）扩展到
# 父状态机 push 相位。参数在批次启动前固定，不按路径调整。
#   E1b = E1 + push_permission
# 目的：
#   b137 全程    —— E1 在 J2 第 189 步 push_not_clear 误回撤；E1b 应继续推进
#   b49_B(s140)  —— 同一 push_not_clear 类失败
#   b22_B(s280)  —— 必须保持 E1 的重进入成功（无回归）
#   b116_B(s208) —— 长程穿越无回归
set -euo pipefail
PROJ="/data1/wangtao/lerobot_training/endovascular"
RES="$PROJ/diagnostics/branch_recovery_research_v3_1"
UNI="$PROJ/diagnostics/unified_long_range_navigation_v1"
T() { echo "$UNI/tasks/task_branch_$1.json"; }
P() { echo "$RES/prefixes/$1.json"; }
OUT="$RES/results"

launch() {
  local tag="$1" task="$2" prefix="$3" steps="$4"
  bash "$RES/launch/start_run.sh" M2R E1B "$task" "$prefix" \
    "$OUT/$tag" "$steps" 720 "$tag" M2R
}

launch v31_e1b_b137   "$(T 137)" ""                 450
launch v31_e1b_b49_B  "$(T 49)"  "$(P b49_B_s140)"  300
launch v31_e1b_b22_B  "$(T 22)"  "$(P b22_B_s280)"  441
launch v31_e1b_b116_B "$(T 116)" "$(P b116_B_s208)" 369

# 资源采样（独立）
cd "$PROJ"
source activate.sh >/dev/null 2>&1
setsid nohup python "$RES/tools/resource_monitor.py" --root "$OUT" \
  --interval-s 60 --out "$RES/results/resource_samples_v3_1_e1b.csv" \
  > "$RES/logs/resource_monitor_v3_1_e1b.log" 2>&1 &
echo "resource_monitor pid=$!"
