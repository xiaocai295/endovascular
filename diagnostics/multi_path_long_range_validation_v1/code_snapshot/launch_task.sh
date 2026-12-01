#!/usr/bin/env bash
# 通用启动器：单 worker、单线程、setsid 脱离工具 job 生命周期。
# 用法: launch_task.sh <task.json> <outdir> <log> [runner_mp 额外参数...]
# 路径在切换到工程根之前解析为绝对路径，避免相对路径落到工程根。
set -euo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
ABS_TASK="$(realpath "$1")"
mkdir -p "$2"
ABS_OUT="$(realpath "$2")"
ABS_LOG="$(realpath -m "$3")"
mkdir -p "$(dirname "$ABS_LOG")"
shift 3
cd "$ROOT"
# shellcheck disable=SC1091
source activate.sh >/dev/null 2>&1
export DISPLAY=:99
setsid nohup python diagnostics/multi_path_long_range_validation_v1/runner_mp.py \
  --task "$ABS_TASK" \
  --outdir "$ABS_OUT" \
  --seed 0 \
  --tip B \
  "$@" \
  > "$ABS_LOG" 2>&1 < /dev/null &
PID=$!
echo "$PID" > "$ABS_OUT/launch.pid"
echo "launched pid=$PID task=$ABS_TASK outdir=$ABS_OUT log=$ABS_LOG extra=$*"
