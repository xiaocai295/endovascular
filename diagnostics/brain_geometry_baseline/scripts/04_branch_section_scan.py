"""04: 全部 157 条中心线分支的局部管腔边界与截面可通行半径（原始 vs 碰撞）。

输出: results/branch_section_scan.csv, results/branch_section_summary.json
"""
from __future__ import annotations

import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gbcommon as gb

OUT = gb.OUT_DIR / "results"
CACHE = Path("/tmp/gb_cache")
MAX_PTS = 10
N_RAYS = 24


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def main():
    raw = np.load(CACHE / "raw_welded.npz")
    coll = np.load(CACHE / "collision_obj.npz")
    q_raw = gb.SurfaceQuery(raw["V"], raw["F"], "raw")
    q_col = gb.SurfaceQuery(coll["V"], coll["F"], "coll")
    branches = gb.load_branches()["branches"]
    log(f"{len(branches)} branches")

    rows = []
    for bi, b in enumerate(branches):
        P = np.asarray(b["coordinates"], dtype=np.float64)
        radii = np.asarray(b["radii"], dtype=np.float64)
        n = len(P)
        if n < 2:
            continue
        idx = np.unique(np.linspace(0, n - 1, min(MAX_PTS, n)).round().astype(int))
        tang = np.gradient(P, axis=0)
        s = gb.arclen(P)
        for i in idx:
            t = tang[i]
            if np.linalg.norm(t) < 1e-9:
                continue
            sr = q_raw.signed_distance(P[i:i + 1])[0]
            sc = q_col.signed_distance(P[i:i + 1])[0]
            rr, _ = q_raw.cross_section_radius(P[i], t, N_RAYS)
            rc, _ = q_col.cross_section_radius(P[i], t, N_RAYS)
            rows.append({
                "branch": b["name"], "branch_type": b.get("branch_type", ""),
                "point_index": int(i), "n_points": int(n),
                "arc_mm": float(s[i]),
                "centerline_radius_mm": float(radii[i]),
                "signed_dist_raw_mm": float(sr),
                "signed_dist_coll_mm": float(sc),
                "signed_delta_mm": float(sc - sr),
                "section_rmin_raw_mm": float(rr) if np.isfinite(rr) else float("nan"),
                "section_rmin_coll_mm": float(rc) if np.isfinite(rc) else float("nan"),
                "section_rmin_delta_mm": float(rc - rr) if np.isfinite(rr) and np.isfinite(rc) else float("nan"),
            })
        if (bi + 1) % 20 == 0:
            log(f"  {bi+1}/{len(branches)}")

    with open(OUT / "branch_section_scan.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)

    d = np.array([r["section_rmin_delta_mm"] for r in rows], dtype=float)
    sd = np.array([r["signed_delta_mm"] for r in rows], dtype=float)
    sr = np.array([r["signed_dist_raw_mm"] for r in rows], dtype=float)
    sc = np.array([r["signed_dist_coll_mm"] for r in rows], dtype=float)
    rc = np.array([r["section_rmin_coll_mm"] for r in rows], dtype=float)
    rr = np.array([r["section_rmin_raw_mm"] for r in rows], dtype=float)

    summary = {
        "n_points": len(rows),
        "section_rmin_delta_mm": {
            "p05": float(np.nanpercentile(d, 5)), "p50": float(np.nanpercentile(d, 50)),
            "p95": float(np.nanpercentile(d, 95)),
            "min": float(np.nanmin(d)), "max": float(np.nanmax(d)),
            "n_abs_gt_0p05": int((np.abs(d) > 0.05).sum()),
            "n_abs_gt_0p10": int((np.abs(d) > 0.10).sum()),
        },
        "signed_delta_mm": {
            "p05": float(np.percentile(sd, 5)), "p50": float(np.percentile(sd, 50)),
            "p95": float(np.percentile(sd, 95)),
            "min": float(sd.min()), "max": float(sd.max()),
            "n_abs_gt_0p05": int((np.abs(sd) > 0.05).sum()),
        },
        "centerline_outside_collision": int((sc <= 0).sum()),
        "centerline_outside_raw": int((sr <= 0).sum()),
        "section_rmin_coll_lt_0p25": int((rc < 0.25).sum()),
        "section_rmin_coll_lt_0p20": int((rc < 0.20).sum()),
        "n_section_nan_coll": int(np.isnan(rc).sum()),
        "n_section_nan_raw": int(np.isnan(rr).sum()),
        "worst_section_delta": sorted(
            [r for r in rows if np.isfinite(r["section_rmin_delta_mm"])],
            key=lambda r: -abs(r["section_rmin_delta_mm"]))[:10],
        "tightest_sections_coll": sorted(
            [r for r in rows if np.isfinite(r["section_rmin_coll_mm"])],
            key=lambda r: r["section_rmin_coll_mm"])[:10],
    }
    with open(OUT / "branch_section_summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    log(f"delta p50={np.nanmedian(d):.4f} p95={np.nanpercentile(d,95):.4f} "
        f"max|.|={np.nanmax(np.abs(d)):.4f}; outside_coll={int((sc<=0).sum())}")


if __name__ == "__main__":
    main()
