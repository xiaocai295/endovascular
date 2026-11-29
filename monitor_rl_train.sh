#!/usr/bin/env bash
# RL 训练监控：每 60s 记录 worker 进程数 / RSS / 内存 / 进度；
# 超限直接停止整个训练进程组（kill -TERM -PGID，10s 后未退则 -KILL）。
# 用法: bash monitor_rl_train.sh <name> <n_worker>
set -u

NAME="${1:?用法: monitor_rl_train.sh <name> <n_worker>}"
NW="${2:-110}"
BASE="/data1/wangtao/lerobot_training/endovascular/results/mt_cerebral"
LAUNCH_DIR="$BASE/_launch"
PID_FILE="$LAUNCH_DIR/${NAME}.pid"
MON_LOG="$LAUNCH_DIR/${NAME}.monitor.log"

# ---- 阈值 ----
MAX_RSS_GB=500        # 训练相关进程总 RSS 上限（110 worker 预估 ~150GB）
MIN_FREE_GB=30        # 系统可用内存下限
MIN_WORKERS=$((NW + 10))        # spawn 进程下限（~2.05 个/worker；连续 3 次低于此值 → 停止）
WARN_WORKERS=$((NW * 2 - 20))   # spawn 预期 ≈ 2.05×NW
STALL_SEC=3600        # 训练日志 1 小时无更新 → 判定卡死
INTERVAL=60

log() { echo "[$(date '+%F %T')] $*" >> "$MON_LOG"; }

stop_training() {
  local reason="$1" pid="$2"
  log "!! 触发停止: $reason → kill -TERM -$pid"
  kill -TERM -"$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null
  sleep 10
  if kill -0 "$pid" 2>/dev/null; then
    log "!! 10s 后仍未退出，发送 -KILL"
    kill -KILL -"$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null
  fi
  log "训练已停止，监控退出"
  exit 0
}

log "monitor 启动 name=$NAME n_worker=$NW interval=${INTERVAL}s"
STRIKES=0
while true; do
  PID=$(cat "$PID_FILE" 2>/dev/null || echo "")
  if [ -z "$PID" ] || ! kill -0 "$PID" 2>/dev/null; then
    log "trainer pid=$PID 不存在，训练已结束；监控退出"
    exit 0
  fi

  RUN_DIR=$(ls -td "$BASE"/*_${NAME} 2>/dev/null | head -1)
  NSPAWN=$(ps -eo cmd | grep -c "[s]pawn_main" || true)
  NRUNSOFA=$(ps -eo cmd | grep -c "[r]unSofa" || true)
  RSS_TOTAL=$(ps -eo rss,cmd | awk '/[M]echanicalThrombectomy_train|[s]pawn_main|[r]unSofa/{s+=$1} END{printf "%.1f", s/1048576}')
  FREE_MEM=$(free -g | awk '/Mem:/{print $7}')
  LOAD=$(cut -d' ' -f1 /proc/loadavg)
  TOP=$(ps -eo rss,cmd --sort=-rss | grep -E "[M]echanicalThrombectomy_train|[s]pawn_main|[r]unSofa" | head -3 | awk '{printf "%.0fMB,", $1/1024}')
  PROG=$(strings "$RUN_DIR/main.log" 2>/dev/null | grep "steps total" | tail -1 | grep -oP '\d+/\s*\d+ steps total' | tail -1)
  EVAL=$(tail -1 "$RUN_DIR.csv" 2>/dev/null | cut -d';' -f1-11)
  # 卡死判据取 main.log 与 SOFA 输出 out 中较新者：heatup/eval 阶段 main.log 可能数小时不写，而 out 持续输出 SOFA 活动
  LOG_AGE=""
  if [ -f "$RUN_DIR/main.log" ] || [ -f "$LAUNCH_DIR/${NAME}.out" ]; then
    A1=$([ -f "$RUN_DIR/main.log" ] && echo $(( $(date +%s) - $(stat -c %Y "$RUN_DIR/main.log") )) || echo 999999)
    A2=$([ -f "$LAUNCH_DIR/${NAME}.out" ] && echo $(( $(date +%s) - $(stat -c %Y "$LAUNCH_DIR/${NAME}.out") )) || echo 999999)
    LOG_AGE=$(( A1 < A2 ? A1 : A2 ))
  fi

  log "spawn=$NSPAWN runSofa=$NRUNSOFA rss=${RSS_TOTAL:-0}GB free=${FREE_MEM:-?}GB load=$LOAD top=[$TOP] steps=[${PROG:-n/a}] log_age=${LOG_AGE}s eval=[$EVAL]"

  # ---- 判定 ----
  if [ "$NSPAWN" -lt "$MIN_WORKERS" ]; then
    STRIKES=$((STRIKES + 1))
    log "worker 过少 ($NSPAWN < $MIN_WORKERS)，第 $STRIKES 次"
  else
    STRIKES=0
    if [ "$NSPAWN" -lt "$WARN_WORKERS" ]; then
      log "注意: spawn=$NSPAWN 低于预期 $WARN_WORKERS"
    fi
  fi

  KILL_REASON=""
  [ -n "$RSS_TOTAL" ] && awk "BEGIN{exit !($RSS_TOTAL > $MAX_RSS_GB)}" && \
    KILL_REASON="总RSS ${RSS_TOTAL}GB > ${MAX_RSS_GB}GB"
  if [ -z "$KILL_REASON" ] && [ -n "$FREE_MEM" ] && [ "$FREE_MEM" -lt "$MIN_FREE_GB" ]; then
    KILL_REASON="系统可用内存 ${FREE_MEM}GB < ${MIN_FREE_GB}GB"
  fi
  [ -z "$KILL_REASON" ] && [ "$STRIKES" -ge 3 ] && \
    KILL_REASON="worker 连续 3 次低于 $MIN_WORKERS"
  if [ -z "$KILL_REASON" ] && [ -n "$LOG_AGE" ] && [ "$LOG_AGE" -gt "$STALL_SEC" ]; then
    KILL_REASON="训练日志 ${STALL_SEC}s 无更新（疑似卡死）"
  fi

  if [ -n "$KILL_REASON" ]; then
    stop_training "$KILL_REASON" "$PID"
  fi
  sleep "$INTERVAL"
done
