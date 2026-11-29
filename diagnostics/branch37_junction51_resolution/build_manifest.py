#!/usr/bin/env python
"""从有效 trajectories/*.json 重建 run_manifest.csv。

只包含 D1/D2/D3 的有效运行；invalid_v2 / invalid_forward_bug /
invalid_global_guard 不在 trajectories/ 内，因此不会进入 manifest。
"""
from __future__ import annotations

import csv
import glob
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TRAJ = os.path.join(HERE, "trajectories")
OUT = os.path.join(HERE, "run_manifest.csv")

FIELDS = [
    "case_id", "group", "controller", "seed", "rot0_wire", "rot0_cath",
    "stages", "hold_steps", "guard_slow", "guard_stall_steps",
    "guard_stop_steps", "guard_from_s", "max_overfeed_mm",
    "rec_retract_v", "rec_retract_max", "rec_roll_deg", "rec_probe_v",
    "rec_probe_steps", "rec_max_attempts",
    "steps_requested", "steps_run", "stopped_by", "stop_reason", "sim_error",
    "max_s_mm", "final_s_mm", "final_actual", "final_ins_w", "final_ins_c",
    "overfeed_mm", "wall_s", "trajectory_json", "trajectory_npz", "note",
]


def main():
    rows = []
    for jf in sorted(glob.glob(os.path.join(TRAJ, "*.json"))):
        d = json.load(open(jf, encoding="utf-8"))
        cid = d["case_id"]
        a = d.get("args", {})
        z = np.load(jf[:-5] + ".npz", allow_pickle=True)
        s = np.asarray(z["path_s"], float)
        ins = np.asarray(z["ins"], float)
        last = d["records"][-1] if d.get("records") else {}
        ctrl = d.get("controller", "C0" if cid.startswith("d1_") else "")
        group = "D1" if cid.startswith("d1_") else (
            "D2" if cid.startswith("d2_") else "D3")
        stages = a.get("stages", "[]")
        try:
            st = json.loads(stages) if isinstance(stages, str) else stages
            stages = ";".join(f"{x['s']}:{x['phase_deg']}" for x in st) if st else ""
        except Exception:
            stages = str(stages)
        rows.append({
            "case_id": cid, "group": group, "controller": ctrl,
            "seed": d.get("seed"),
            "rot0_wire": round(float(d["initial"]["rot0"][0]), 4),
            "rot0_cath": round(float(d["initial"]["rot0"][1]), 4),
            "stages": stages, "hold_steps": a.get("hold_steps", ""),
            "guard_slow": a.get("guard_slow", ""),
            "guard_stall_steps": a.get("guard_stall_steps", ""),
            "guard_stop_steps": a.get("guard_stop_steps", ""),
            "guard_from_s": a.get("guard_from_s", ""),
            "max_overfeed_mm": a.get("max_overfeed_mm", ""),
            "rec_retract_v": a.get("rec_retract_v", ""),
            "rec_retract_max": a.get("rec_retract_max", ""),
            "rec_roll_deg": a.get("rec_roll_deg", ""),
            "rec_probe_v": a.get("rec_probe_v", ""),
            "rec_probe_steps": a.get("rec_probe_steps", ""),
            "rec_max_attempts": a.get("rec_max_attempts", ""),
            "steps_requested": d.get("steps_requested"),
            "steps_run": d.get("steps_run"),
            "stopped_by": d.get("stopped_by"),
            "stop_reason": d.get("stop_reason", ""),
            "sim_error": d.get("sim_error"),
            "max_s_mm": round(float(np.max(s)), 3) if len(s) else "",
            "final_s_mm": round(float(last.get("path_s", 0.0)), 3) if last else "",
            "final_actual": last.get("actual", ""),
            "final_ins_w": round(float(ins[-1, 0]), 3) if len(ins) else "",
            "final_ins_c": round(float(ins[-1, 1]), 3) if len(ins) else "",
            "overfeed_mm": (round(float(ins[-1, 0] - s[-1]), 3) if len(ins) else ""),
            "wall_s": round(float(d.get("wall_s", 0.0)), 1),
            "trajectory_json": jf,
            "trajectory_npz": jf[:-5] + ".npz",
            "note": a.get("note", ""),
        })
    order = {"D1": 0, "D2": 1, "D3": 2}
    rows.sort(key=lambda r: (order.get(r["group"], 9), r["case_id"]))
    with open(OUT, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {OUT} ({len(rows)} valid rows)")


if __name__ == "__main__":
    main()
