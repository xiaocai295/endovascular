"""正式几何评价：按论文冻结严格评价器（executable_refinement.FROZEN_EVALUATOR_CONFIG）。

协议要点（全部来自规划工程正式实现，不在本脚本内重定义）：
  * 端点保持的 0.100 mm 弧长重采样，不做任何平滑（evaluate_frozen）
  * 曲率 = 相邻段转角 / 平均段长（angle/ds），κ_max ≤ 1.5 /mm 为正式判据；
    κ_p95 / κ_p99 仅作诊断
  * 壁面净空 = 规划 ESDF（d_safe = 0.200 mm）；虚拟障碍净空单独记录
  * 端点误差容限 0.5 mm

附加（与 V2 对齐/区分）：
  * circumradius κ_max：V2 使用的三点外接圆口径，用于解释 V2 的 1/26
  * collision-mesh 有符号净空：SOFA 实际碰撞网格
  * 10× Laplacian 平滑（α=0.5，即正式推理的导出端平滑）后的指标与正式导出闸门状态
  * 拓扑一致性：相对该查询共同解剖参考路线的最大横向偏差与覆盖率
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

VN = Path("/data1/wangtao/lerobot_training/vascular_navigation")
CORE = VN / "src/vascular_navigation/core"
for p in (str(CORE), str(VN)):
    if p not in sys.path:
        sys.path.insert(0, p)

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
sys.path.insert(0, str(ENDO / "diagnostics/brain_navigation_physical_baseline/candidate_env"))
sys.path.insert(0, str(ENDO / "diagnostics/cadfr_physical_validation_v2/scripts"))

from executable_refinement import (  # noqa: E402
    SceneResources, evaluate_frozen, resample_path_by_arclength,
    compute_curvature_1permm, CURVATURE_LIMIT_1_PER_MM, DSAFE_MM, ENDPOINT_TOL_MM,
)
from vessel_safety import VesselSafety  # noqa: E402

CASE = VN / "data/processed/brain"
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
HERE = Path(__file__).resolve().parent
OUT = HERE.parent


def smooth_10x(P, iters=10, alpha=0.5):
    pts = np.asarray(P, float).copy()
    for _ in range(iters):
        avg = 0.5 * (pts[:-2] + pts[2:])
        pts[1:-1] = (1.0 - alpha) * pts[1:-1] + alpha * avg
    return pts


def kappa_circumradius(P_mm):
    pts = np.asarray(P_mm, float) / 1000.0
    if pts.shape[0] < 3:
        return 0.0
    p0, p1, p2 = pts[:-2], pts[1:-1], pts[2:]
    v01, v12, v02 = p1 - p0, p2 - p1, p2 - p0
    a = np.linalg.norm(v01, axis=1)
    b = np.linalg.norm(v12, axis=1)
    c = np.linalg.norm(v02, axis=1)
    cr = np.linalg.norm(np.cross(v01, v02), axis=1)
    valid = (a > 1e-9) & (b > 1e-9) & (c > 1e-9) & (cr > 1e-12)
    R = np.full(a.shape, 1e6)
    R[valid] = (a * b * c)[valid] / np.maximum(2.0 * cr[valid], 1e-24)
    return float((1.0 / np.maximum(R, 1e-12) / 1e3).max())


def route_deviation(P_mm, route_mm):
    """返回 (最大横向偏差 mm, 覆盖率, 末端到目标距离 mm)。"""
    from scipy.spatial import cKDTree
    a = np.asarray(route_mm, float)
    seg = np.linalg.norm(np.diff(a, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    tree = cKDTree(a)
    d, idx = tree.query(np.asarray(P_mm, float))
    max_dev = float(d.max())
    cov = float(s[idx].max() / max(s[-1], 1e-9))
    return max_dev, cov


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=("v2check", "v3"), required=True)
    args = ap.parse_args()

    res = SceneResources.load(CASE)
    saf = VesselSafety(MESH)
    print(f"[geom] ESDF ok, collision faces={saf.n_faces}", flush=True)

    rows = []
    if args.mode == "v2check":
        man = json.load(open(ENDO / "data/ica_paths/brain_ca_dfr/manifest.json", encoding="utf-8"))
        entries = [e for e in man["paths"] if e.get("status") == "ok"]
        fixed_dir = ENDO / "diagnostics/cadfr_physical_validation_v1/paths"
        start = np.array([57.28, 86.30, 5.91]) * 1e-3
        for e in entries:
            b = e["branch"]
            goal = np.asarray(e["goal_mm"], float) * 1e-3
            variants = {
                "coarse": ENDO / f"data/ica_paths/brain/{b}_coarse.npy",
                "fixed": fixed_dir / f"{b}_fixed_ltto.npy",
                "cadfr_raw": ENDO / e["raw_ltto"],
                "cadfr_delivered": ENDO / e["out"],
            }
            for arm, f in variants.items():
                if not Path(f).is_file():
                    print(f"[geom][MISSING] {b} {arm}", flush=True)
                    continue
                P = np.load(f).astype(float)
                rows.append(eval_one(P, start, goal, b, arm, res, saf, route_mm=None))
    else:
        man = json.load(open(OUT / "query_manifest.json", encoding="utf-8"))
        for q in man["queries"]:
            qid = q["query_id"]
            start = np.asarray(q["start_mm"], float) * 1e-3
            goal = np.asarray(q["goal_mm"], float) * 1e-3
            route = np.load(OUT / q["route_file"]).astype(float)
            for arm in ("coarse", "fixed", "rule", "cadfr"):
                f = OUT / "paths" / qid / f"{arm}.npy"
                if not f.is_file():
                    print(f"[geom][MISSING] {qid} {arm}", flush=True)
                    continue
                P = np.load(f).astype(float)
                rows.append(eval_one(P, start, goal, qid, arm, res, saf, route_mm=route))

    tags = "formal_geometry_26_frozen" if args.mode == "v2check" else "formal_geometry"
    outdir = OUT / "results"
    outdir.mkdir(parents=True, exist_ok=True)
    with open(outdir / f"{tags}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    json.dump(rows, open(outdir / f"{tags}.json", "w"), indent=1, ensure_ascii=False)

    # 汇总
    keys = sorted({r["group"] for r in rows})
    print(f"\n{'group':18s} {'arm':16s} {'n':>3} {'formal_pass':>11} {'kmax_med':>8} "
          f"{'kmax_worst':>10} {'k99_med':>7} {'wall_min':>8} {'circ_max':>8}")
    for g in keys:
        for arm in ("coarse", "fixed", "rule", "cadfr", "cadfr_raw", "cadfr_delivered"):
            sub = [r for r in rows if r["group"] == g and r["arm"] == arm]
            if not sub:
                continue
            print(f"{g:18s} {arm:16s} {len(sub):3d} "
                  f"{sum(r['formal_pass'] for r in sub):11d} "
                  f"{np.median([r['kappa_max'] for r in sub]):8.3f} "
                  f"{max(r['kappa_max'] for r in sub):10.3f} "
                  f"{np.median([r['kappa_p99'] for r in sub]):7.3f} "
                  f"{min(r['wall_min_esdf_mm'] for r in sub):8.3f} "
                  f"{max(r['kappa_circumradius_max'] for r in sub):8.3f}")
    return 0


def eval_one(P, start_m, goal_m, group, arm, res, saf, route_mm):
    P = np.asarray(P, float)
    fr = evaluate_frozen(P, res, start_m=start_m, goal_m=goal_m)
    Q = resample_path_by_arclength(P, 0.1)
    P_mm = Q * 1000.0
    circ = kappa_circumradius(P_mm)
    sd = saf.query.signed_clearance(P_mm)
    sm = smooth_10x(P)
    fr_sm = evaluate_frozen(sm, res, start_m=start_m, goal_m=goal_m)
    sm_metric = {
        "kappa_p95_smoothed": fr_sm.get("curvature_p95_1_per_mm", float("nan")),
        "kappa_max_smoothed": fr_sm.get("curvature_max_1_per_mm", float("nan")),
        "wall_min_smoothed_mm": fr_sm.get("wall_min_mm", float("nan")),
        "obs_min_smoothed_mm": fr_sm.get("obstacle_min_mm", float("nan")),
    }
    # 正式推理导出闸门（infer_path): 平滑后 kappa_p95 <= 1.5 且 wall/obs >= 0.2
    gate = bool(
        np.isfinite(sm_metric["kappa_p95_smoothed"]) and sm_metric["kappa_p95_smoothed"] <= 1.5
        and np.isfinite(sm_metric["wall_min_smoothed_mm"]) and sm_metric["wall_min_smoothed_mm"] >= 0.2
        and np.isfinite(sm_metric["obs_min_smoothed_mm"]) and sm_metric["obs_min_smoothed_mm"] >= 0.2
    )
    row = {
        "group": group, "arm": arm,
        "n_points_raw": int(P.shape[0]),
        "length_mm": round(float(fr.get("path_length_mm", float("nan"))), 4),
        "kappa_max": round(float(fr.get("curvature_max_1_per_mm", float("nan"))), 6),
        "kappa_p95": round(float(fr.get("curvature_p95_1_per_mm", float("nan"))), 6),
        "kappa_p99": round(float(fr.get("curvature_p99_1_per_mm", float("nan"))), 6),
        "kappa_mean": round(float(fr.get("curvature_mean_1_per_mm", float("nan"))), 6),
        "kappa_circumradius_max": round(circ, 6),
        "wall_min_esdf_mm": round(float(fr.get("wall_min_mm", float("nan"))), 4),
        "wall_mean_esdf_mm": round(float(fr.get("wall_mean_mm", float("nan"))), 4),
        "obs_min_mm": round(float(fr.get("obstacle_min_mm", float("nan"))), 4),
        "endpoint_error_mm": round(float(fr.get("endpoint_error_mm", float("nan"))), 4),
        "collision_min_mm": round(float(sd.min()), 4),
        "kappa_ok": bool(fr.get("curvature_max_1_per_mm", 1e9) <= CURVATURE_LIMIT_1_PER_MM),
        "wall_ok": bool(fr.get("wall_min_mm", -1e9) >= DSAFE_MM),
        "obs_ok": bool(fr.get("obstacle_min_mm", -1e9) >= DSAFE_MM),
        "endpoint_ok": bool(fr.get("endpoint_error_mm", 1e9) <= ENDPOINT_TOL_MM),
        "formal_pass": bool(fr.get("success_strict_max", False)),
        "failure_flags": fr.get("failure_flags", ""),
        "kappa_p95_smoothed": round(float(sm_metric["kappa_p95_smoothed"]), 6),
        "kappa_max_smoothed": round(float(sm_metric["kappa_max_smoothed"]), 6),
        "wall_min_smoothed_mm": round(float(sm_metric["wall_min_smoothed_mm"]), 4),
        "formal_infer_gate_pass": gate,
    }
    if route_mm is not None:
        dev, cov = route_deviation(P_mm, np.asarray(route_mm, float))
        row["max_lateral_dev_from_route_mm"] = round(dev, 4)
        row["route_coverage"] = round(cov, 4)
    return row


if __name__ == "__main__":
    raise SystemExit(main())
