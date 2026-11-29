#!/usr/bin/env python
"""E2：小位移基端送丝后的远端响应。"""
from __future__ import annotations

import csv
import os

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
    cases = sorted({r["case_id"] for r in rows if r["case_id"].startswith("e2_")})
    out = []
    for cid in cases:
        rs = sorted([r for r in rows if r["case_id"] == cid], key=lambda r: int(r["t"]))
        pulse = [r for r in rs if r["phase"] == "probe_pulse"]
        if not pulse:
            continue
        tp = int(pulse[0]["t"])
        pre = next(r for r in rs if int(r["t"]) == tp - 1)
        post = [r for r in rs if int(r["t"]) >= tp]
        arcs = np.array([fnum(r["arc51"]) for r in post])
        arc_pre = fnum(pre["arc51"])
        arc_immediate = fnum(post[0]["arc51"]) - arc_pre
        arc_max = float(np.max(arcs)) - arc_pre
        arc_final = fnum(post[-1]["arc51"]) - arc_pre
        rev = [r for r in post[1:] if fnum(r["move_dot_t51"]) < -0.2]
        out.append({
            "case_id": cid,
            "pulse_vw_cmd_mm_s": pulse[0].get("cmd_vw", ""),
            "pulse_actual_d_ins_mm": pulse[0]["d_ins_w"],
            "arc_pre_mm": round(arc_pre, 3),
            "arc_at_pulse_end_mm": round(fnum(post[0]["arc51"]), 3),
            "delta_arc_immediate_mm": round(arc_immediate, 4),
            "delta_arc_max_mm": round(arc_max, 4),
            "delta_arc_final_mm": round(arc_final, 4),
            "reverse_steps": len(rev),
            "signed_pre": pre["signed_tip"],
            "signed_min_post": round(min(fnum(r["signed_tip"]) for r in post), 3),
            "n_contacts_pre": pre["n_contacts"],
            "n_contacts_tip_pre": pre["n_contacts_tip"],
            "n_contacts_tip_post_max": max(int(fnum(r["n_contacts_tip"], 0)) for r in post),
            "jtip_geo_pre": pre["jtip_geo_deg"],
            "jtip_geo_post": post[-1]["jtip_geo_deg"],
            "active_arc_pre": pre["active_arc"],
            "active_arc_post": post[-1]["active_arc"],
            "lcp_warn_post": int(sum(fnum(r["lcp_warn"], 0) for r in post)),
            "result": ("A_forward" if arc_final >= 0.05 and not rev else
                       ("B_no_forward" if arc_max <= 0.05 else "C_partial")),
        })
    if not out:
        print("no e2 rows")
        return
    with open(os.path.join(HERE, "micro_push_results.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    for r in out:
        print(r)
    print("wrote micro_push_results.csv")


if __name__ == "__main__":
    main()
