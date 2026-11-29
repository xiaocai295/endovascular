#!/usr/bin/env python
"""微导管（与导丝分开）在本轮 D1/D2/D3 中的最远到达。"""
from __future__ import annotations

import csv
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, HERE)
sys.path.insert(0, OLD)
import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402


def main():
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    B = EC.load_branches()
    sign = {}
    for nm, b in B.items():
        s0 = path.project(b.c[0])[0]
        s1 = path.project(b.c[-1])[0]
        sign[nm] = 1.0 if s0 <= s1 else -1.0

    def proj(p, nm):
        b = B[nm]
        a = b.c[:-1]
        ab = b.c[1:] - a
        den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
        t = np.clip(np.einsum("ij,ij->i", p[None, :] - a, ab) / den, 0, 1)
        q = a + t[:, None] * ab
        d = np.linalg.norm(p[None, :] - q, axis=1)
        k = int(np.argmin(d))
        arc_raw = float(b.s[k] + t[k] * (b.s[k + 1] - b.s[k]))
        arc = arc_raw if sign[nm] > 0 else b.length - arc_raw
        return float(d[k]), arc, float(b.r[k])

    rows = []
    for jf in sorted(glob.glob(os.path.join(HERE, "trajectories", "*.json"))):
        d = json.load(open(jf, encoding="utf-8"))
        cid = d["case_id"]
        ct = [r.get("catheter_tip") for r in d["records"]]
        ct = [np.asarray(x, float) for x in ct if x is not None]
        if not ct:
            continue
        s = [path.project(p)[0] for p in ct]
        best = {}
        for nm in ("brain_branch_156", "brain_branch_48", "brain_branch_49",
                   "brain_branch_50", "brain_branch_51"):
            vals = [proj(p, nm) for p in ct]
            # 只在 d <= 1.3*r 内统计
            ok = [(arc, dd) for dd, arc, r in vals if dd <= 1.3 * r]
            best[nm.replace("brain_branch_", "")] = round(max([a for a, _ in ok] or [0]), 2)
        rows.append({
            "case_id": cid,
            "controller": d.get("controller", "C0" if cid.startswith("d1_") else ""),
            "catheter_max_path_s": round(max(s), 2),
            "catheter_final_path_s": round(s[-1], 2),
            "wire_max_path_s": round(max(r["path_s"] for r in d["records"]), 2),
            "branch_max_arc_156": best["156"],
            "branch_max_arc_48": best["48"],
            "branch_max_arc_49": best["49"],
            "branch_max_arc_50": best["50"],
            "branch_max_arc_51": best["51"],
        })
        print(rows[-1])
    if rows:
        with open(os.path.join(HERE, "catheter_summary.csv"), "w", newline="",
                  encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
