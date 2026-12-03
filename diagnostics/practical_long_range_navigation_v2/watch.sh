#!/usr/bin/env bash
# 一屏状态：三条 run 的步数/弧长 + 资源与监控动作（只读 progress.json，避免解析日志）
set -u
ROOT="/data1/wangtao/lerobot_training/endovascular"
PDIR="$ROOT/diagnostics/practical_long_range_navigation_v2"
echo "== $(date '+%F %T') load=$(cut -d' ' -f1-3 /proc/loadavg) avail=$(awk '/MemAvailable/{printf "%.0f", $2/1048576}' /proc/meminfo)GB swap=$(awk '/SwapTotal/{t=$2}/SwapFree/{f=$2}END{printf "%.0f",(t-f)/1024}' /proc/meminfo)MB =="
source "$ROOT/activate.sh" >/dev/null 2>&1
python3 - "$PDIR" <<'PY'
import json, os, sys
from pathlib import Path
pdir = Path(sys.argv[1])
for name in ("A_phase", "B_long", "C_ratchet"):
    rd = pdir / "runs" / name
    pid = (rd / "launch.pid").read_text().strip() if (rd / "launch.pid").exists() else "?"
    alive = os.path.exists(f"/proc/{pid}")
    st = ""
    try:
        d = json.loads((rd / "progress.json").read_text())
        rec = d["records"][-1] if d.get("records") else {}
        st = (f"step={d.get('step')} arc={d.get('max_arc_mm',0):7.3f} "
              f"gd={rec.get('goal_distance_mm',0):6.2f} lat={rec.get('lateral_mm',0):4.2f} "
              f"xw={rec.get('material_mm',0):6.2f} xc={rec.get('cath_material_mm',0):6.2f} "
              f"mode={rec.get('mode','')} stop={d.get('stop_reason')}")
    except Exception as exc:
        st = f"(no progress: {type(exc).__name__})"
    n_ev = 0
    f = rd / "j2_trace.jsonl"
    if f.exists():
        n_ev = sum(1 for _ in f.open())
    print(f"{name:10s} alive={int(alive)} j2_events={n_ev:3d} {st}")
PY
echo "-- monitor (last 3) --"
tail -3 "$PDIR/runs/_monitor/monitor.csv" 2>/dev/null | cut -d, -f1,2,4,5,6,8,12,13,14,15
