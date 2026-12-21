#!/usr/bin/env bash
# C1 候选研究续作检查入口：单一状态文件 + 一条已验证的恢复检查命令。
# 用法：bash resume_check.sh
set -uo pipefail
RES=/data1/wangtao/lerobot_training/endovascular/diagnostics/branch_recovery_research_c1
echo "== C1 状态 =="
cat "$RES/summary/finalize_v5.json" 2>/dev/null | /data1/envs/rl_sim/bin/python -c "import json,sys; d=json.load(sys.stdin); print('exit:', d.get('exit'), 'runs:', d.get('n_runs'))" 2>/dev/null || echo "无状态文件"
echo ""
echo "== 运行中进程 =="
for pidf in "$RES"/logs/*.pid; do
  [ -e "$pidf" ] || continue
  tag=$(basename "$pidf" .pid)
  pid=$(cat "$pidf" 2>/dev/null)
  if kill -0 "$pid" 2>/dev/null; then
    echo "RUNNING $tag pid=$pid"
  else
    echo "DEAD    $tag pid=$pid"
  fi
done
echo ""
echo "== 心跳/完成状态 =="
for d in "$RES"/results/*/; do
  [ -d "$d" ] || continue
  name=$(basename "$d")
  if [ -f "$d/heartbeat.jsonl" ]; then
    last=$(tail -n 1 "$d/heartbeat.jsonl" 2>/dev/null)
    echo "$name :: $last"
  fi
  if [ -f "$d/run_nav.json" ]; then
    /data1/envs/rl_sim/bin/python -c "
import json,sys
nav=json.load(open('$d/run_nav.json'))
s=nav.get('summary',{})
print('$name :: steps',len(nav.get('records',[])),'stop',s.get('stop_reason'),'arrived',s.get('arrived'))
" 2>/dev/null
  fi
done
