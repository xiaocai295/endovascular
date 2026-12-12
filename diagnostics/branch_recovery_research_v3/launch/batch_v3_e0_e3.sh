#!/usr/bin/env bash
# V3 第一批：b22 最小干预 E0/E1(+重复)/E2/E3，b116 回归 E0/E1。
# 参数在批次启动前固定：160 实验步；不按路径名调参。
set -euo pipefail
PROJ="/data1/wangtao/lerobot_training/endovascular"
RES="$PROJ/diagnostics/branch_recovery_research_v3"
UNI="$PROJ/diagnostics/unified_long_range_navigation_v1"
T22="$UNI/tasks/task_branch_22.json"
T116="$UNI/tasks/task_branch_116.json"
P22="$RES/prefixes/b22_B_s280.json"
P116="$RES/prefixes/b116_B_s208.json"
OUT="$RES/results"

launch() {
  local tag="$1" inter="$2" task="$3" prefix="$4" steps="$5" wall="$6"
  bash "$RES/launch/start_run.sh" M2R "$inter" "$task" "$prefix" \
    "$OUT/$tag" "$steps" "$wall" "$tag" M2R
}

# b22：281 + 160 = 441 总步
launch v3_b22_E0      E0 "$T22" "$P22" 441 720
launch v3_b22_E0R     E0 "$T22" "$P22" 441 720
launch v3_b22_E1      E1 "$T22" "$P22" 441 720
launch v3_b22_E1R     E1 "$T22" "$P22" 441 720
launch v3_b22_E2      E2 "$T22" "$P22" 441 720
launch v3_b22_E3      E3 "$T22" "$P22" 441 720
# b116：209 + 160 = 369 总步
launch v3_b116_E0     E0 "$T116" "$P116" 369 600
launch v3_b116_E1     E1 "$T116" "$P116" 369 600

# 资源采样（独立进程，不影响实验）
cd "$PROJ"
source activate.sh >/dev/null 2>&1
setsid nohup python "$RES/tools/resource_monitor.py" --root "$OUT" \
  --interval-s 60 --out "$RES/results/resource_samples_v3.csv" \
  > "$RES/logs/resource_monitor_v3.log" 2>&1 &
echo "resource_monitor pid=$!"
