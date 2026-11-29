#!/usr/bin/env python
"""E1：比较不同进入深度在零基端动作下的保持/回退。"""
from __future__ import annotations

import csv
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TL = os.path.join(HERE, "mechanics_timeline.csv")


def fnum(v, default=np.nan):
    try:
        return float(v)
    except Exception:
        return default


def main():
    rows = list(csv.DictReader(open(TL, encoding="utf-8")))
    cases = sorted({r["case_id"] for r in rows if r["case_id"].startswith("e1_")})
    out = []
    for cid in cases:
        rs = sorted([r for r in rows if r["case_id"] == cid], key=lambda r: int(r["t"]))
        split = max(int(r["t"]) for r in rs if r["phase"] == "replay")
        init = next(r for r in rs if int(r["t"]) == split)
        hold = [r for r in rs if int(r["t"]) > split]
        if not hold:
            continue
        arcs = np.array([fnum(r["arc51"]) for r in hold])
        final = hold[-1]
        max_arc = float(np.max(arcs))
        min_arc = float(np.min(arcs))
        # 近似稳定：连续 3 步 arc 变化 <0.01 mm 且尖端位移 <0.02 mm
        stable_t = ""
        for i in range(2, len(hold)):
            a3 = arcs[i - 2:i + 1]
            p = np.array([[fnum(hold[j]["tip_x"]), fnum(hold[j]["tip_y"]),
                           fnum(hold[j]["tip_z"])] for j in (i - 2, i - 1, i)])
            d3 = np.linalg.norm(np.diff(p, axis=0), axis=1)
            if np.ptp(a3) < 0.01 and np.max(d3) < 0.02:
                stable_t = int(hold[i]["t"])
                break
        tip_frac = np.mean([fnum(r["n_contacts_tip"], 0) > 0 for r in hold])
        out.append({
            "case_id": cid, "t_split": split,
            "arc_at_split": round(fnum(init["arc51"]), 3),
            "arc_max": round(max_arc, 3),
            "arc_min": round(min_arc, 3),
            "arc_final": round(fnum(final["arc51"]), 3),
            "recoil_from_split": round(fnum(init["arc51"]) - fnum(final["arc51"]), 3),
            "recoil_from_max": round(max_arc - fnum(final["arc51"]), 3),
            "stable_t": stable_t,
            "signed_at_split": init["signed_tip"],
            "signed_min": round(min(fnum(r["signed_tip"]) for r in hold), 3),
            "lcp_warn_hold": int(sum(fnum(r["lcp_warn"], 0) for r in hold)),
            "contacts_at_split": init["n_contacts"],
            "contacts_tip_frac": round(float(tip_frac), 3),
            "jtip_geo_start": init["jtip_geo_deg"],
            "jtip_geo_end": final["jtip_geo_deg"],
            "active_arc_start": init["active_arc"],
            "active_arc_end": final["active_arc"],
            "shape_0_5_turn_start": init["shape_0_5_turn"],
            "shape_0_5_turn_end": final["shape_0_5_turn"],
            "shape_0_5_lateral_start": init["shape_0_5_lateral"],
            "shape_0_5_lateral_end": final["shape_0_5_lateral"],
            "shape_5_10_available": final["shape_5_10_arc"] not in ("", "nan"),
            "shape_10_20_available": final["shape_10_20_available"],
        })
    if not out:
        print("no e1 rows in mechanics_timeline.csv")
        return
    with open(os.path.join(HERE, "entry_depth_comparison.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    for r in out:
        print(r)
    print("wrote entry_depth_comparison.csv")


if __name__ == "__main__":
    main()
