"""后处理：从 round5 runner 输出中提取本轮要求的口径。

输出：
  - 轨迹（每环境步的弧长/横向/双器械尖端）
  - 通过安全检查的最大路径进度（按环境步：该步全部子步 ok）
  - 含失败子步的最大路径进度
  - 最小实体间隙 / 最小连续（胶囊）间隙 及发生位置
  - 目标分支进入情况
  - 失败机制（若有）
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

run_dir = Path(sys.argv[1]).resolve()
d = json.load(open(run_dir / "run_round5.json"))
recs = d["records"]
st = d["safety_trace"]
summary = d["summary"]
SUB = 44

rows = []
for i, r in enumerate(recs):
    s0, s1 = i * SUB, min((i + 1) * SUB, len(st))
    chunk = st[s0:s1]
    ok_all = all(bool(c.get("ok")) for c in chunk) if chunk else True
    g = [float(c.get("min_surface_gap", 1e9)) for c in chunk] or [float("nan")]
    cg = []
    for c in chunk:
        cc = c.get("capsule_check") or {}
        cg.append(float(cc.get("min_gap", 1e9)))
    cg = cg or [float("nan")]
    rows.append({
        "step": r.get("step"), "phase": r.get("phase"), "mode": r.get("mode"),
        "arc_mm": r.get("arc_mm"), "lateral_mm": r.get("lateral_mm"),
        "cath_arc_mm": r.get("cath_arc_mm"),
        "xw": (r.get("xtips_mm") or [None, None])[0],
        "xc": (r.get("xtips_mm") or [None, None])[1],
        "tip": r.get("tip_pos_mm"), "cath_tip": r.get("cath_tip_pos_mm"),
        "safety_ok": ok_all,
        "min_gap_mm": float(np.nanmin(g)),
        "min_capsule_gap_mm": float(np.nanmin(cg)),
        "n_bad_substeps": int(sum(0 if bool(c.get("ok")) else 1 for c in chunk)),
    })

safe_steps = [x for x in rows if x["safety_ok"]]
out = {
    "run_dir": str(run_dir),
    "summary": {k: summary.get(k) for k in (
        "case", "seed", "device_profile", "physics_profile", "wire_only",
        "n_env_steps", "n_substeps", "stop_reason", "error", "safety_stopped")},
    "n_records": len(recs),
    "max_arc_all_mm": float(max(x["arc_mm"] for x in rows if x["arc_mm"] is not None)),
    "max_arc_safety_ok_mm": float(max((x["arc_mm"] for x in safe_steps),
                                     default=float("nan"))),
    "max_cath_arc_mm": float(max(x["cath_arc_mm"] for x in rows
                                if x["cath_arc_mm"] is not None)),
    "min_gap_all_mm": float(np.nanmin([x["min_gap_mm"] for x in rows])),
    "min_capsule_gap_all_mm": float(np.nanmin([x["min_capsule_gap_mm"] for x in rows])),
    "n_bad_steps": int(sum(0 if x["safety_ok"] else 1 for x in rows)),
    "first_bad_step": next((x for x in rows if not x["safety_ok"]), None),
    "last_safe_step": safe_steps[-1] if safe_steps else None,
    "checkpoints": {
        "cp25": next((x for x in rows if (x["arc_mm"] or 0) >= 25), None),
        "cp40": next((x for x in rows if (x["arc_mm"] or 0) >= 40), None),
        "cp55": next((x for x in rows if (x["arc_mm"] or 0) >= 55), None),
    },
    "entry": {k: summary.get(k) for k in ()},
    "traj": rows,
}
files = {p.name for p in run_dir.iterdir()}
out["files"] = sorted(files)
if "entry_records.csv" in files:
    lines = (run_dir / "entry_records.csv").read_text().strip().splitlines()
    out["entry_records_head"] = lines[:2]
    out["entry_records_tail"] = lines[-3:]
if "checkpoints.json" in files:
    cps = json.load(open(run_dir / "checkpoints.json"))
    out["checkpoint_names"] = {k: {kk: vv for kk, vv in v.items() if kk != "frame"}
                               for k, v in cps.items()}

print(json.dumps({k: v for k, v in out.items() if k != "traj"},
                 indent=2, ensure_ascii=False))
(run_dir / "post_analysis.json").write_text(json.dumps(out, indent=2, ensure_ascii=False))
with open(run_dir / "traj_table.csv", "w") as f:
    f.write("step,phase,mode,arc_mm,lateral_mm,cath_arc_mm,xw,xc,safety_ok,"
            "min_gap_mm,min_capsule_gap_mm,n_bad_substeps\n")
    for x in rows:
        f.write(f"{x['step']},{x['phase']},{x['mode']},{x['arc_mm']},{x['lateral_mm']},"
                f"{x['cath_arc_mm']},{x['xw']},{x['xc']},{x['safety_ok']},"
                f"{x['min_gap_mm']:.6f},{x['min_capsule_gap_mm']:.6f},"
                f"{x['n_bad_substeps']}\n")
print("\nwritten", run_dir / "post_analysis.json", "and traj_table.csv")
