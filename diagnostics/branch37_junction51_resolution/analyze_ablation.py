#!/usr/bin/env python
"""D2 控制器消融统计：C0/C1/C2 × 3 个初始相位。"""
from __future__ import annotations

import csv
import glob
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, HERE)
sys.path.insert(0, OLD)
import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402

ERR_RE = re.compile(r"No convergence in unbuilt nlcp gaussseidel function")


def lcp_total(cid):
    p = os.path.join(HERE, "raw_logs", f"{cid}.log")
    if not os.path.exists(p):
        return 0
    return sum(1 for line in open(p, encoding="utf-8", errors="ignore")
               if ERR_RE.search(line))


def main():
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    bindex = EC.BranchIndex(EC.load_branches(), path)
    rows = []
    files = (sorted(glob.glob(os.path.join(HERE, "trajectories", "d2_*.json")))
             + sorted(glob.glob(os.path.join(HERE, "trajectories", "d3_*.json"))))
    for jf in files:
        cid = os.path.basename(jf)[:-5]
        d = json.load(open(jf, encoding="utf-8"))
        events, summary, _ = EC.classify_case(jf, path, bindex)
        ctrl = d.get("controller", "")
        stages = d.get("args", {}).get("stages", "[]")
        cond = "?"
        try:
            st = json.loads(stages)
            cond = f"{st[-1]['phase_deg']:.0f}@{st[-1]['s']:.0f}" if st else "none"
        except Exception:
            pass
        e51 = [e for e in events if e.branch == "brain_branch_51"]
        e50 = [e for e in events if e.branch == "brain_branch_50"]
        e49 = [e for e in events if e.branch == "brain_branch_49"]
        e156 = [e for e in events if e.branch == "brain_branch_156"]
        e48 = [e for e in events if e.branch == "brain_branch_48"]
        z = np.load(os.path.join(HERE, "trajectories", f"{cid}.npz"),
                    allow_pickle=True)
        s = np.asarray(z["path_s"], float)
        ins = np.asarray(z["ins"], float)
        cp = np.asarray(z["contacts_point"], float)
        best51 = "none"
        for e in e51:
            if e.event.startswith("sustained"):
                best51 = "sustained"
                break
            if e.event.startswith("rapid"):
                best51 = "rapid"
            elif e.event.startswith("brief") and best51 == "none":
                best51 = "brief"
        rows.append({
            "case_id": cid, "controller": ctrl, "condition": cond,
            "seed": d.get("seed"), "steps_run": d.get("steps_run"),
            "stopped_by": d.get("stopped_by"),
            "stop_reason": d.get("stop_reason", ""),
            "branch51_entry": best51,
            "branch51_max_depth_mm": round(summary["max_51_depth"], 2),
            "branch50_entry": "yes" if summary["sustained_50"] else "no",
            "branch50_max_depth_mm": round(summary["max_50_depth"], 2),
            "branch49_max_depth_mm": round(summary["max_49_depth"], 2),
            "branch156_max_depth_mm": round(max([e.max_depth_mm for e in e156] or [0]), 2),
            "branch48_max_depth_mm": round(max([e.max_depth_mm for e in e48] or [0]), 2),
            "max_s_mm": round(float(np.max(s)), 2),
            "final_s_mm": round(float(s[-1]), 2),
            "overfeed_mm": round(float(ins[-1, 0] - s[-1]), 2),
            "max_contacts": int(np.max(cp)) if len(cp) else 0,
            "lcp_warnings": lcp_total(cid),
            "min_signed_mm": round(summary["min_signed"], 3),
            "retract_50": summary["retract_50"],
            "note": d.get("args", {}).get("note", ""),
        })
        print(rows[-1])

    if not rows:
        print("no d2 trajectories")
        return
    with open(os.path.join(HERE, "controller_ablation.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("\n=== summary by controller ===")
    for ctrl in ("C0", "C1", "C2", "C3"):
        rr = [r for r in rows if r["controller"] == ctrl]
        if not rr:
            continue
        print(f"{ctrl}: n={len(rr)} 51_sustained={sum(r['branch51_entry']=='sustained' for r in rr)} "
              f"51_any={sum(r['branch51_entry']!='none' for r in rr)} "
              f"50_entries={sum(r['branch50_entry']=='yes' for r in rr)} "
              f"50_max_depth={max(r['branch50_max_depth_mm'] for r in rr)} "
              f"overfeed_max={max(r['overfeed_mm'] for r in rr)} "
              f"lcp_max={max(r['lcp_warnings'] for r in rr)}")


if __name__ == "__main__":
    main()
