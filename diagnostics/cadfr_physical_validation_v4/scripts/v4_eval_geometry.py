"""V4 几何评价（需 vtk，用 SOFA 运行环境）：论文冻结严格评价器，raw 与 P_s 两种口径。"""
from __future__ import annotations

import csv
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

VN = Path("/data1/wangtao/lerobot_training/vascular_navigation")
CORE = VN / "src/vascular_navigation/core"
for p in (str(CORE), str(VN)):
    if p not in sys.path:
        sys.path.insert(0, p)
ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
sys.path.insert(0, str(ENDO / "diagnostics/brain_navigation_physical_baseline/candidate_env"))

from executable_refinement import SceneResources, evaluate_frozen, resample_path_by_arclength  # noqa: E402
from vessel_safety import VesselSafety  # noqa: E402

CASE = VN / "data/processed/brain"
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
HERE = Path(__file__).resolve().parent
OUT = HERE.parent
RES = OUT / "results"
ARMS = ("coarse", "fixed", "rule", "cadfr")


def main() -> int:
    res = SceneResources.load(CASE)
    saf = VesselSafety(MESH)
    man = json.load(open(OUT / "query_manifest.json", encoding="utf-8"))
    rows = []
    for q in man["queries"]:
        qid = q["query_id"]
        route = np.load(OUT / q["route_file"]).astype(float)
        for arm in ARMS:
            for proto, fn in (("raw", f"{arm}_raw.npy"), ("P_s", f"{arm}.npy")):
                f = OUT / "paths" / qid / fn
                if not f.is_file():
                    print(f"[MISSING] {qid} {fn}")
                    continue
                P = np.load(f).astype(float)
                fr = evaluate_frozen(P, res)
                Q = resample_path_by_arclength(P, 0.1) * 1000.0
                sd = saf.query.signed_clearance(Q)
                d = cKDTree(route).query(Q)[0]
                rows.append({
                    "query_id": qid, "branch": q["branch"], "arm": arm, "protocol": proto,
                    "length_mm": round(float(fr["path_length_mm"]), 3),
                    "kappa_max": round(float(fr["curvature_max_1_per_mm"]), 4),
                    "kappa_p99": round(float(fr["curvature_p99_1_per_mm"]), 4),
                    "kappa_p95": round(float(fr["curvature_p95_1_per_mm"]), 4),
                    "wall_min_esdf_mm": round(float(fr["wall_min_mm"]), 4),
                    "collision_min_mm": round(float(sd.min()), 4),
                    "endpoint_error_mm": round(float(fr["endpoint_error_mm"]), 4),
                    "max_dev_from_route_mm": round(float(d.max()), 4),
                    "formal_pass": bool(fr["success_strict_max"]),
                    "failure_flags": fr["failure_flags"],
                    "path_sha256": hashlib.sha256(f.read_bytes()).hexdigest()[:16],
                })
    with open(RES / "formal_geometry_v4.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    json.dump(rows, open(RES / "formal_geometry_v4.json", "w"), indent=1, ensure_ascii=False)
    print(f"{'query':9s} {'arm':6s} {'proto':4s} {'L':>7} {'kmax':>7} {'k99':>6} {'wall':>6} {'dev':>6} {'pass':>5}")
    for r in rows:
        print(f"{r['query_id']:9s} {r['arm']:6s} {r['protocol']:4s} {r['length_mm']:7.2f} "
              f"{r['kappa_max']:7.3f} {r['kappa_p99']:6.3f} {r['wall_min_esdf_mm']:6.3f} "
              f"{r['max_dev_from_route_mm']:6.2f} {str(r['formal_pass']):>5}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
