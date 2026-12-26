"""逐步动作与响应表（§8 交付物）：把 run_nav 记录、监测观测、v4/bsf 事件
按控制步合并为单表（每步：动作前状态、请求动作、实际执行量、动作后状态、
分支归属、G/F 触发与相位）。

用法：python tools/step_table.py --run-dir <r> --junction J2 --out <json>
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--junction", default="")
    ap.add_argument("--step0", type=int, default=-1)
    ap.add_argument("--step1", type=int, default=10 ** 9)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    run = Path(args.run_dir)
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in nav.get("records") or [] if r.get("step") is not None
            and int(r["step"]) >= 0]
    by_step = {int(r["step"]): r for r in recs}
    rows = []
    p = run / "entry_states.jsonl"
    entry_by_dec = {}
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                o = json.loads(line)
            except Exception:
                continue
            if o.get("junction") == args.junction:
                ds = o.get("decision_step")
                if ds is not None:
                    entry_by_dec[int(ds)] = o
    events = []
    p = run / "v4_events.jsonl"
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                e = json.loads(line)
            except Exception:
                continue
            if e.get("junction") == args.junction and e.get("control_step") is not None:
                events.append(e)
    ev_by = {}
    for e in events:
        ev_by.setdefault(int(e["control_step"]), []).append(
            {k: e.get(k) for k in ("event", "to", "competitor", "why",
                                   "s_w", "depth") if k in e})
    for step in sorted(by_step):
        if not (args.step0 <= step <= args.step1):
            continue
        r = by_step[step]
        entry = entry_by_dec.get(step)
        rows.append({
            "step": step,
            "mode": r.get("mode"),
            "requested_action": r.get("requested_action"),
            "action": r.get("action"),
            "material_delta_mm": r.get("material_delta_mm"),
            "arc_delta_mm": r.get("arc_delta_mm"),
            "tip_delta_tangential_mm": r.get("tip_delta_tangential_mm"),
            "s_w": r.get("arc_mm"),
            "lateral_mm": r.get("lateral_mm"),
            "xtip_w": r.get("material_mm"),
            "xtip_c": r.get("cath_material_mm"),
            "tip_pos_mm": r.get("tip_pos_mm"),
            "goal_distance_mm": r.get("goal_distance_mm"),
            "branch": (r.get("branch") or {}).get("nearest"),
            "min_gap_mm": (r.get("safety") or {}).get("min_surface_gap"),
            "entry_state": None if entry is None else entry.get("state"),
            "depth_target": None if entry is None
            else entry.get("depth_target_mm"),
            "competitors": None if entry is None else entry.get("competitors"),
            "events": ev_by.get(step, []),
        })
    Path(args.out).write_text(json.dumps(
        {"schema": "bsf_step_table_v1", "run": str(run),
         "junction": args.junction, "rows": rows},
        ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({"n_rows": len(rows), "out": args.out}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
