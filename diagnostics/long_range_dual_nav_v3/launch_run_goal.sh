#!/usr/bin/env bash
# v3 正式运行启动脚本（单 worker、单线程；setsid 脱离工具 job 生命周期）
# 用法：bash diagnostics/long_range_dual_nav_v3/launch_run_goal.sh
set -euo pipefail
ROOT="/data1/wangtao/lerobot_training/endovascular"
cd "$ROOT"
# shellcheck disable=SC1091
source activate.sh >/dev/null 2>&1
export DISPLAY=:99
OUTDIR="diagnostics/long_range_dual_nav_v3/run_goal"
LOG="diagnostics/long_range_dual_nav_v3/run_goal.log"
setsid nohup python diagnostics/long_range_dual_nav_v3/runner_v4.py \
  --outdir "$OUTDIR" \
  --seed 0 \
  --tip B \
  --mode cold \
  --carina-roll 0 \
  --carina-v 1.5 \
  --creep-v 1.2 \
  --v-open 7.0 \
  --v-open-max-s 57 \
  --v-open-kappa 0.85 \
  --endgame-from 80.0 \
  --endgame-exposure-min 10.0 \
  --endgame-cath-max-v 3.0 \
  --ego-push-v 2.6 \
  --ego-push-v-hi 2.8 \
  --ego-max-cycles 16 \
  --max-nav-steps 420 \
  --max-wall-min 405 \
  > "$LOG" 2>&1 < /dev/null &
echo "launched pid=$! log=$LOG"
