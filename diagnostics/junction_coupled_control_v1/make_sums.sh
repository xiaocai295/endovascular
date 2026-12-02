#!/usr/bin/env bash
# 生成本轮归档 SHA256 清单（源码、任务、配置、报告、图件、每条 run 的关键原始数据）。
set -euo pipefail
cd "$(dirname "$0")"
OUT=SHA256SUMS.txt
: > "$OUT"
# 顶层源码/配置/报告
for f in *.py *.md *.json *.sh tests/*.py tasks/*.json; do
  [ -f "$f" ] && sha256sum "$f" >> "$OUT"
done
# 每条 run 的关键原始数据（不包含中间 tmp）
for d in runs/*/; do
  for f in run_meta.json preflight.json jx_meta.json run_nav.json jx_summary.json \
           progress.json progress.npz safety_trace.csv health.jsonl launch.pid; do
    [ -f "$d$f" ] && sha256sum "$d$f" >> "$OUT"
  done
done
# 图件
for f in figures/*.png; do [ -f "$f" ] && sha256sum "$f" >> "$OUT"; done
sort -k2 "$OUT" -o "$OUT"
wc -l "$OUT"
