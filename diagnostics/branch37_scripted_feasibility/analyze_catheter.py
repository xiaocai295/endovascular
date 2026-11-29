#!/usr/bin/env python
"""微导管跟随分析（与导丝分开统计）。

只对包含 catheter_tip 字段的运行（g2_full_*）做：
    - 微导管尖端路径投影 / 到各支距离；
    - 是否在 156 / 48 / 49 / 51 管腔内持续前进（与导丝同一套判据）；
    - 相对导丝尖端的滞后。
"""
from __future__ import annotations

import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import diag_lib as L  # noqa: E402
from analyze_entries import B, project_to_branch, proximal_sign  # noqa: E402

TRAJ = os.path.join(HERE, "trajectories")
TARGET = ["brain_branch_156", "brain_branch_48", "brain_branch_49",
          "brain_branch_51", "brain_branch_116", "brain_branch_65",
          "brain_branch_37"]


def main():
    rows = []
    for f in sorted(os.listdir(TRAJ)):
        if not f.endswith(".json"):
            continue
        cid = f[:-5]
        j = json.load(open(os.path.join(TRAJ, f), encoding="utf-8"))
        z = np.load(os.path.join(TRAJ, f"{cid}.npz"), allow_pickle=True)
        recs = j.get("records", [])
        if not recs or "catheter_tip" not in recs[len(recs) // 2]:
            continue
        ctips, ws = [], []
        for r in recs:
            ct = r.get("catheter_tip")
            if ct is None:
                ctips.append(None)
            else:
                ctips.append(np.asarray(ct, dtype=float))
            ws.append(float(r["path_s"]))
        valid = [i for i, c in enumerate(ctips) if c is not None]
        if not valid:
            continue
        # 微导管尖端的路径投影
        path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
        cs = [path.project(ctips[i])[0] for i in valid]
        signed = L.signed_clearance(np.asarray([ctips[i] for i in valid]),
                                    L.COLLISION_OBJ)
        # 分支进入（同一判据：网格内 + 最近支 + 运动方向）
        entries = []
        for name in TARGET:
            sgn = proximal_sign(name, path)
            arc, d, rloc = [], [], []
            for i in valid:
                dd, araw, rl, tang, k = project_to_branch(ctips[i], name)
                arc.append(araw if sgn > 0 else B[name]["len"] - araw)
                d.append(dd)
                rloc.append(rl)
            arc, d, rloc = np.asarray(arc), np.asarray(d), np.asarray(rloc)
            inside = (d <= 1.6 * rloc) & (signed > 0)
            best = 0
            t = 0
            while t < len(inside):
                if not inside[t]:
                    t += 1
                    continue
                t0 = t
                while t + 1 < len(inside) and inside[t + 1]:
                    t += 1
                gain = float(arc[t] - arc[t0])
                if gain > best:
                    best = gain
                t += 1
            entries.append((name.replace("brain_branch_", ""), round(best, 2)))
        rows.append({
            "case_id": cid,
            "catheter_max_path_s": round(float(max(cs)), 2),
            "final_path_s": round(float(cs[-1]), 2),
            "wire_max_path_s": round(float(max(ws)), 2),
            "min_signed": round(float(np.min(signed)), 3),
            "branch_arc_gains": "; ".join(f"{n}:{g}" for n, g in entries if g > 0),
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
