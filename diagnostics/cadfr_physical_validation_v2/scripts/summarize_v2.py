"""V2 汇总：逐查询 × 逐臂的执行指标、配对差值、局部几何。"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent
RES = OUT / "results"
sys.path.insert(0, str(ENDO / "diagnostics/brain_navigation_physical_baseline/candidate_env"))
from vessel_safety import VesselSafety  # noqa: E402

QUERIES = [("Q1_b126_hc", "brain_branch_126", 10, 30),
           ("Q2_b22_bif", "brain_branch_22", 50, 70),
           ("Q3_b0_narrow", "brain_branch_0", 104, 124)]
ARMS = ("coarse", "cadfr", "fixed")


def kappa_three_point(P_mm):
    pts = np.asarray(P_mm / 1000.0, float)
    N = len(pts)
    R = np.full(N, np.inf)
    p0, p1, p2 = pts[:-2], pts[1:-1], pts[2:]
    v01, v12, v02 = p1 - p0, p2 - p1, p2 - p0
    a, b, c = [np.linalg.norm(v, axis=1) for v in (v01, v12, v02)]
    cr = np.linalg.norm(np.cross(v01, v02), axis=1)
    valid = (a > 1e-9) & (b > 1e-9) & (c > 1e-9) & (cr > 1e-12)
    Ri = np.full(N - 2, 1e6)
    Ri[valid] = (a * b * c)[valid] / np.maximum(2 * cr[valid], 1e-24)
    R[1:-1] = Ri
    R[0], R[-1] = R[1], R[-2]
    return 1.0 / np.maximum(R, 1e-12) / 1e3


def main() -> int:
    saf = VesselSafety(ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj")
    rows = []
    for q, branch, s0, s1 in QUERIES:
        for arm in ARMS:
            f = RES / f"{q}_{arm}.json"
            if not f.exists():
                print(f"[skip] {q} {arm}")
                continue
            d = json.load(open(f, encoding="utf-8"))
            s = d["summary"]
            steps = d["steps"]
            npz = np.load(RES / f"{q}_{arm}.npz")
            local = npz["local_path"].astype(float)
            k = kappa_three_point(local)
            sd = saf.query.signed_clearance(local)
            gaps = [x["gap_min_mm"] for x in steps if np.isfinite(x["gap_min_mm"])]
            rows.append({
                "query": q, "branch": branch, "window_mm": f"{s0}-{s1}", "arm": arm,
                "path_len_mm": round(float(np.sum(np.linalg.norm(np.diff(local, axis=0), axis=1))), 3),
                "kappa_max": round(float(k.max()), 3),
                "kappa_p99": round(float(np.percentile(k, 99)), 3),
                "path_wall_min_mm": round(float(sd.min()), 3),
                "path_wall_mean_mm": round(float(sd.mean()), 3),
                "steps": s.get("steps_run"), "stop": s.get("stop_reason"),
                "final_frac": round(float(s.get("final_frac") or 0.0), 3),
                "window_reached": s.get("window_reached"),
                "wall_time_s": round(float(s.get("run_wall_s") or 0.0), 1),
                "min_gap_mm": round(float(min(gaps)), 4) if gaps else None,
                "mean_gap_mm": round(float(np.mean(gaps)), 4) if gaps else None,
                "contact_time_ratio": (round(float(s["contact_time_ratio"]), 3)
                                       if s.get("contact_time_ratio") is not None else None),
                "load_mean_mN": (round(float(s["load_mean_mN"]), 4)
                                 if s.get("load_mean_mN") is not None else None),
                "load_p95_mN": (round(float(s["load_p95_mN"]), 4)
                                if s.get("load_p95_mN") is not None else None),
                "load_peak_mN": (round(float(s["load_peak_mN"]), 4)
                                 if s.get("load_peak_mN") is not None else None),
                "load_cum_mN_s": (round(float(s["load_cum_mN_s"]), 5)
                                  if s.get("load_cum_mN_s") is not None else None),
                "neg_impulses": s.get("n_negative_impulses"),
                "safety_latched": s.get("safety_latched"),
            })

    if not rows:
        print("no results")
        return 2
    with open(RES / "v2_query_summary.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    cols = ["query", "arm", "path_len_mm", "kappa_max", "kappa_p99", "path_wall_min_mm",
            "steps", "final_frac", "window_reached", "min_gap_mm", "mean_gap_mm",
            "contact_time_ratio", "load_mean_mN", "load_p95_mN", "load_peak_mN",
            "load_cum_mN_s", "stop"]
    print("| " + " | ".join(cols) + " |")
    print("|" + "---|" * len(cols))
    for r in rows:
        print("| " + " | ".join(str(r[c]) for c in cols) + " |")

    # 配对差值（相对 coarse）
    print("\n== paired deltas vs coarse ==")
    by = {(r["query"], r["arm"]): r for r in rows}
    pair_rows = []
    for q, *_ in QUERIES:
        base = by.get((q, "coarse"))
        if not base:
            continue
        for arm in ("cadfr", "fixed"):
            cur = by.get((q, arm))
            if not cur:
                continue
            pr = {
                "query": q, "arm": arm,
                "d_final_frac": round(cur["final_frac"] - base["final_frac"], 3),
                "d_steps": (cur["steps"] - base["steps"]) if (cur["steps"] and base["steps"]) else None,
                "d_min_gap_mm": (round(cur["min_gap_mm"] - base["min_gap_mm"], 4)
                                 if cur["min_gap_mm"] is not None and base["min_gap_mm"] is not None else None),
                "d_mean_gap_mm": (round(cur["mean_gap_mm"] - base["mean_gap_mm"], 4)
                                  if cur["mean_gap_mm"] is not None and base["mean_gap_mm"] is not None else None),
                "d_load_mean_mN": (round(cur["load_mean_mN"] - base["load_mean_mN"], 4)
                                   if cur["load_mean_mN"] is not None and base["load_mean_mN"] is not None else None),
                "d_contact_ratio": (round(cur["contact_time_ratio"] - base["contact_time_ratio"], 3)
                                    if cur["contact_time_ratio"] is not None
                                    and base["contact_time_ratio"] is not None else None),
                "d_kappa_p99": round(cur["kappa_p99"] - base["kappa_p99"], 3),
            }
            pair_rows.append(pr)
            print(pr)
    with open(RES / "v2_paired_deltas.csv", "w", newline="", encoding="utf-8") as f:
        if pair_rows:
            w = csv.DictWriter(f, fieldnames=list(pair_rows[0].keys()))
            w.writeheader()
            w.writerows(pair_rows)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
