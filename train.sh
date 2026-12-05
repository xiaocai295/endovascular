#!/usr/bin/env bash
# 服务器训练入口 —— 上传到 endovascular/train.sh
# 用法: bash train.sh -d cuda -nw 4 --name run1
#
# 状态：历史复现入口（DualDeviceNav 主动脉双器械基线），不属于脑血管研究
# 物理后端。新研究入口见
#   diagnostics/brain_first_bifurcation_navigation/candidate_env/research_entry.py
# 在真实物理等价性验证完成前，不得把本脚本当作正式研究训练入口。
#
# cwd 固定在工程根，结果/checkpoint/日志全部落盘到 endovascular/results/ 下。

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/activate.sh"
cd "$SCRIPT_DIR"

python repositories/stEVE_training/training_scripts/DualDeviceNav_train.py "$@"