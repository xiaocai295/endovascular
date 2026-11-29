#!/usr/bin/env python
"""从 trajectories/*.json 重建 run_manifest.csv（保证字段与轨迹一致）。

保留已有 manifest 中的 group / note（如果存在）。
"""
from __future__ import annotations

import csv
import glob
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
TRAJ = os.path.join(HERE, "trajectories")
OUT = os.path.join(HERE, "run_manifest.csv")

FIELDS = [
    "case_id", "group", "impl", "seed", "rot0_wire", "rot0_cath",
    "policy", "phase_deg", "phase_at",
    "pre_s_mm", "stages", "hold_steps", "v_w", "v_c", "steps_requested",
    "steps_run", "stopped_by", "sim_error", "max_s_mm", "final_s_mm",
    "final_actual", "final_d156_mm", "final_ins_w", "final_ins_c",
    "overfeed_mm", "wall_s", "trajectory_json", "trajectory_npz", "note",
]


def main():
    old = {}
    if os.path.exists(OUT):
        for r in csv.DictReader(open(OUT, encoding="utf-8")):
            old[r["case_id"]] = r
    rows = []
    for f in sorted(glob.glob(os.path.join(TRAJ, "*.json"))):
        d = json.load(open(f, encoding="utf-8"))
        zpath = f[:-5] + ".npz"
        import numpy as np
        s = ins = None
        if os.path.exists(zpath):
            z = np.load(zpath, allow_pickle=True)
            if "path_s" in z:
                s = np.asarray(z["path_s"], float)
            if "ins" in z:
                ins = np.asarray(z["ins"], float)
        rec = d.get("records", [])
        last = rec[-1] if rec else {}
        a = d.get("args", {})
        stages = a.get("stages")
        if stages and stages != "[]":
            try:
                stages = ";".join(f"{x['s']}:{x['phase_deg']}" for x in json.loads(stages))
            except Exception:
                pass
        else:
            stages = ""
        pol = d.get("policy")
        use_phase = pol in ("phase", "steer_phase", "phase_steer")
        rows.append({
            "case_id": d["case_id"],
            "group": old.get(d["case_id"], {}).get("group", ""),
            "impl": d.get("impl"), "seed": d.get("seed"),
            "rot0_wire": round(float(d["initial"]["rot0"][0]), 4),
            "rot0_cath": round(float(d["initial"]["rot0"][1]), 4),
            "policy": d.get("policy"),
            "phase_deg": a.get("phase_deg", "") if use_phase else "",
            "phase_at": a.get("phase_at", "") if use_phase else "",
            "pre_s_mm": a.get("pre_s_mm", "") if use_phase else "",
            "stages": stages,
            "hold_steps": a.get("hold_steps", "") if pol in ("phase_steer", "multi_stage") else "",
            "v_w": a.get("v_w", ""), "v_c": a.get("v_c", ""),
            "steps_requested": d.get("steps_requested"),
            "steps_run": d.get("steps_run"),
            "stopped_by": d.get("stopped_by"),
            "sim_error": d.get("sim_error"),
            "max_s_mm": round(float(s.max()), 3) if s is not None else "",
            "final_s_mm": round(float(last.get("path_s", 0.0)), 3) if last else "",
            "final_actual": last.get("actual", ""),
            "final_d156_mm": round(float(last.get("d_branches", {}).get(
                "brain_branch_156", 0.0)), 3) if last else "",
            "final_ins_w": round(float(ins[-1, 0]), 3) if ins is not None else "",
            "final_ins_c": round(float(ins[-1, 1]), 3) if ins is not None else "",
            "overfeed_mm": (round(float(ins[-1, 0] - s[-1]), 3)
                            if ins is not None and s is not None else ""),
            "wall_s": round(float(d.get("wall_s", 0.0)), 1),
            "trajectory_json": f, "trajectory_npz": zpath,
            "note": old.get(d["case_id"], {}).get("note", ""),
        })
    order = {"G0-A": 0, "G0-B": 0, "G1-purepush-phase": 1, "G1-baseline": 2,
             "G1-repeat": 3, "G2-junction2": 4, "G2-full": 5,
             "G2-junction3": 6, "LCP": 7}
    rows.sort(key=lambda r: (order.get(r["group"], 9), r["case_id"]))
    with open(OUT, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {OUT} ({len(rows)} rows)")


if __name__ == "__main__":
    main()
