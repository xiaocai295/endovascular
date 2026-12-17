#!/usr/bin/env bash
# V4 批次启动器：逐个启动 + 启动存活校验 + 失败最多重试 1 次。
# 用法：bash launch/batch_v4.sh <batch_name> <spec_file>
# spec 每行：TAG INTERVENTION TASK PREFIX_OR_- MAX_STEPS MAX_WALL_MIN
set -euo pipefail

BATCH="${1:?batch}"
SPEC="${2:?spec}"
PROJ="/data1/wangtao/lerobot_training/endovascular"
RES="$PROJ/diagnostics/branch_recovery_research_v4"
OUT="$RES/results"
mkdir -p "$RES/logs" "$OUT"

PIDS=()
launch_one() {
  local tag="$1" inter="$2" task="$3" prefix="$4" steps="$5" wall="$6"
  local attempt=0 max=2
  while [ "$attempt" -lt "$max" ]; do
    attempt=$((attempt+1))
    local outdir="$OUT/$tag"
    if [ -e "$outdir" ] && [ -n "$(ls -A "$outdir" 2>/dev/null || true)" ]; then
      echo "[batch] skip non-empty $outdir" >&2
      return 2
    fi
    local pfx="$prefix"
    [ "$prefix" = "-" ] && pfx=""
    bash "$RES/launch/start_run_v4.sh" "$inter" "$task" "$pfx" "$outdir" \
      "$steps" "$wall" "$tag" >> "$RES/logs/$BATCH.launch.log" 2>&1 || true
    local pid
    pid=$(cat "$RES/logs/$tag.pid" 2>/dev/null || echo "")
    # 启动校验：最多等 240 s 出现 [nav] 且进程存活
    local ok=0
    for _ in $(seq 1 48); do
      sleep 5
      if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
        if grep -q '^\[nav\]' "$RES/logs/$tag.log" 2>/dev/null; then
          ok=1; break
        fi
      else
        break
      fi
    done
    if [ "$ok" = "1" ]; then
      echo "[batch] $tag started pid=$pid attempt=$attempt"
      PIDS+=("$pid")
      return 0
    fi
    echo "[batch] $tag startup failed attempt=$attempt" >&2
  done
  echo "[batch] $tag FAILED after $max attempts" >&2
  return 1
}

while read -r TAG INTER TASK PREFIX STEPS WALL; do
  [ -z "${TAG:-}" ] && continue
  case "$TAG" in \#*) continue;; esac
  launch_one "$TAG" "$INTER" "$TASK" "$PREFIX" "$STEPS" "$WALL" || true
done < "$SPEC"

if [ "${#PIDS[@]}" -gt 0 ]; then
  setsid nohup python "$RES/tools/resource_monitor_v4.py" \
    $(for p in "${PIDS[@]}"; do echo -n "--pid $p "; done) \
    --interval-s 60 --out "$RES/results/resource_v4_$BATCH.csv" \
    > "$RES/logs/resource_$BATCH.log" 2>&1 &
  echo "$!" > "$RES/logs/resource_$BATCH.pid"
  echo "[batch] resource_monitor pid=$!"
fi
echo "[batch] done launching $BATCH"
