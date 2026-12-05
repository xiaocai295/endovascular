#!/usr/bin/env bash
# RL 训练启动脚本（后台 + 进程组管理）
# 用法: bash launch_rl_train.sh <name> [n_worker] [cuda_visible_dev]
#   - 训练进程用 setsid 独立成组，组 ID = 主进程 PID（监控脚本按组整体停止）
#   - 输出/日志: results/mt_cerebral/_launch/<name>.out / <name>.pid
set -euo pipefail

# ---------------------------------------------------------------------------
# 状态（2026-12 工程收口）：正式训练入口尚未迁移到研究物理后端。
# 本脚本仍显式使用 mirage_marathon_v1 + production_point_line_v1，即被禁止
# 用于新研究任务的旧 Point/Line 物理环境；训练 env 也仍实例化旧 Adapter。
# 因此默认拒绝启动。仅历史复现允许同时显式设置：
#   EVE_ALLOW_LEGACY_TRAINING=1  （本脚本闸门）
#   EVE_ALLOW_LEGACY_POINT_LINE=1（device_profile 层闸门）
# 研究物理后端入口（本轮只做配置解析，不跑训练）：
#   diagnostics/brain_first_bifurcation_navigation/candidate_env/research_entry.py
# ---------------------------------------------------------------------------
if [[ "${EVE_ALLOW_LEGACY_TRAINING:-0}" != "1" ]]; then
  cat >&2 <<'MSG'
!! 拒绝启动：launch_rl_train.sh 是历史 Point/Line 训练入口，未迁移到研究物理后端。
   研究后端尚未通过真实物理等价性验证，禁止直接放行大规模训练。
   仅历史复现：EVE_ALLOW_LEGACY_TRAINING=1 EVE_ALLOW_LEGACY_POINT_LINE=1 \
                bash launch_rl_train.sh <name> [n_worker] [gpu]
MSG
  exit 9
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
NAME="${1:?用法: launch_rl_train.sh <name> [n_worker] [cuda_visible_dev]}"
NW="${2:-110}"
CUDA_DEV="${3:-1}"

cd "$SCRIPT_DIR"
source "$SCRIPT_DIR/activate.sh"

LAUNCH_DIR="$SCRIPT_DIR/results/mt_cerebral/_launch"
mkdir -p "$LAUNCH_DIR"

# Xvfb 检查（xdpyinfo 可能未安装，直接查进程）
if ! pgrep -f "Xvfb :99" >/dev/null 2>&1; then
  echo "!! Xvfb :99 未运行，SOFA 无头渲染可能失败" >&2
  exit 3
fi

# GPU 检查：目标物理卡空闲显存（GB）
FREE_GPU=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits -i "$CUDA_DEV" 2>/dev/null || echo 0)
echo "物理 GPU $CUDA_DEV 空闲 ${FREE_GPU} MiB"
if [ "${FREE_GPU:-0}" -lt 8000 ] 2>/dev/null; then
  echo "!! GPU $CUDA_DEV 空闲显存 < 8GB，请换卡（当前 8 卡仅 0 号被占用）" >&2
  exit 4
fi

echo "启动训练: name=$NAME n_worker=$NW 物理GPU=$CUDA_DEV (cuda:0)"
# 预算（maxIt=3000 实测探索态 ~50s/步、110 worker ≈ 2 步/秒总量）：
# heatup 2e5 ≈ 12h，训练 5e5 ≈ 2.5-3 天，每 1e5 探索步 eval 一次（10 seeds），
# 耐心 10 次无提升自动早停；可 --resume 续训。
# 物理参数（dt/LMD/maxIt/接触密度）为穿壁平衡，一律不动；提速只靠并行度与预算。
setsid env DISPLAY=:99 CUDA_VISIBLE_DEVICES="$CUDA_DEV" \
  python repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py \
    -nw "$NW" -d cuda:0 -n "$NAME" \
    --path-manifest data/ica_paths/brain_stitched/manifest.json \
    --device-profile mirage_marathon_v1 \
    --physics-profile production_point_line_v1 \
    --heatup-steps 200000 \
    --eval-every 100000 \
    --train-steps 500000 \
    --batch-size 32 \
    --buffer-size 50000 \
    --eval-seeds 10 \
    --worker-finish-timeout 300 \
    > "$LAUNCH_DIR/${NAME}.out" 2>&1 &
# setsid 在作业控制下会 fork，$! 是瞬时父进程；以实际 python 进程为准
sleep 3
TRAIN_PID=$(pgrep -f "MechanicalThrombectomy_train.py -nw ${NW} .* -n ${NAME}" | head -1)
TRAIN_PID="${TRAIN_PID:-$!}"
echo "$TRAIN_PID" > "$LAUNCH_DIR/${NAME}.pid"
echo "trainer pid=$TRAIN_PID (进程组 -$TRAIN_PID), 输出=$LAUNCH_DIR/${NAME}.out"

# 监控（后台）
nohup bash "$SCRIPT_DIR/monitor_rl_train.sh" "$NAME" "$NW" \
  > /dev/null 2>&1 &
echo "monitor 已启动: monitor_rl_train.sh $NAME $NW"
