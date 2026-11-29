#!/bin/bash
# mt_cerebral_path_v1 监控：每 10min 记录 eval 指标 + 训练进度 + 资源占用
# 输出: results/mt_cerebral/<run>/monitor.log
RUN_DIR=$(ls -td /data1/wangtao/lerobot_training/endovascular/results/mt_cerebral/*mt_cerebral_path_v1 2>/dev/null | head -1)
[ -z "$RUN_DIR" ] && { echo "run dir not found"; exit 1; }
CSV="${RUN_DIR}.csv"
LOG="$RUN_DIR/monitor.log"
echo "monitor started $(date '+%F %T'), run=$RUN_DIR" >> "$LOG"

while true; do
  TS=$(date '+%F %T')
  # 训练进度（最近一条 steps total）
  PROG=$(strings "$RUN_DIR/main.log" 2>/dev/null | grep "steps total" | tail -1 | grep -oP '\d+/ *\d+ steps total' | tail -1)
  # 最新 eval 行（CSV 最后一条数据行）
  EVAL=$(tail -1 "$CSV" 2>/dev/null | cut -d';' -f1-11)
  # 资源：spawn 进程数、训练相关进程总 RSS(GB)、卡2显存、load
  NSPAWN=$(ps -eo cmd | grep -c "[s]pawn_main")
  RSS=$(ps -eo rss,cmd | awk '/[M]echanicalThrombectomy_train|[s]pawn_main|[r]unSofa/{s+=$1} END{printf "%.1f", s/1048576}')
  GPU=$(nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits -i 2 2>/dev/null)
  LOAD=$(cut -d' ' -f1 /proc/loadavg)
  echo "[$TS] steps_total=[$PROG] spawn=$NSPAWN rss=${RSS}G gpu2=${GPU}MiB load=$LOAD eval=[$EVAL]" >> "$LOG"
  sleep 600
done
