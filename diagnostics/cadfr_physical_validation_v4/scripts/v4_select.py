"""V4 查询筛选与冻结（物理运行前确定，不依据任何物理结果）。

筛选协议（与论文正式归档对齐）：
  P_s：对四臂统一施加正式推理的导出平滑（10× Laplacian, α=0.5），再按论文冻结严格评价器判定；
       这样 CA-DFR 用的是其正式交付路径（data/ica_paths/brain_ca_dfr/<b>_smoothed.npy），
       其余三臂施加完全相同的平滑，不存在“只给某一方法额外平滑”。
  1) 候选池 = 论文正式批量中 status=ok 的 26 条 CA-DFR 路径；
  2) 条件 A：CA-DFR 严格几何可行（κ_max ≤1.5、ESDF ≥0.2 mm、端点 ≤0.5 mm）且 Coarse 不可行；
  3) 条件 B：CA-DFR 与 Fixed-LTTO 路径实际不同（最大点距 >0.05 mm，即 profile 非全 default）；
  4) 排序：路径长度升序（统一推进预算下可比性最高），取前 3；
  5) 复核 SOFA 合理初始化（起点=ICA 入口、初始安全间隙 >0）。

输出 results/candidate_table.csv、query_manifest.json/.csv、paths/route_<qid>.npy（共同解剖路线）
"""
from __future__ import annotations

import csv
import glob
import hashlib
import json
import os
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
VN = Path("/data1/wangtao/lerobot_training/vascular_navigation")
V3 = ENDO / "diagnostics/cadfr_physical_validation_v3"
HERE = Path(__file__).resolve().parent
OUT = HERE.parent
PATHS = OUT / "paths"
CASE = VN / "data/processed/brain"
BR = ENDO / "data/ica_paths/brain"
CADFR = ENDO / "data/ica_paths/brain_ca_dfr"
FIXED = ENDO / "diagnostics/cadfr_physical_validation_v1/paths"
ICA = np.array([57.28, 86.30, 5.91])  # mm, 正式 ICA 入口


def smooth_10x(P, iters=10, alpha=0.5):
    pts = np.asarray(P, float).copy()
    for _ in range(iters):
        avg = 0.5 * (pts[:-2] + pts[2:])
        pts[1:-1] = (1.0 - alpha) * pts[1:-1] + alpha * avg
    return pts


def strict_metrics(P_m):
    """用 V3 的冻结评价器算严格指标（平滑后）。"""
    import sys
    sys.path.insert(0, str(VN / "src/vascular_navigation/core"))
    from executable_refinement import (SceneResources, evaluate_frozen,
                                       CURVATURE_LIMIT_1_PER_MM, DSAFE_MM, ENDPOINT_TOL_MM)
    res = _RES
    fr = evaluate_frozen(P_m, res)
    return {
        "kappa_max": fr["curvature_max_1_per_mm"],
        "kappa_p99": fr["curvature_p99_1_per_mm"],
        "kappa_p95": fr["curvature_p95_1_per_mm"],
        "wall_min_mm": fr["wall_min_mm"],
        "endpoint_error_mm": fr["endpoint_error_mm"],
        "length_mm": fr["path_length_mm"],
        "pass": bool(fr["curvature_max_1_per_mm"] <= CURVATURE_LIMIT_1_PER_MM
                     and fr["wall_min_mm"] >= DSAFE_MM
                     and fr["endpoint_error_mm"] <= ENDPOINT_TOL_MM),
    }


_RES = None


def main() -> int:
    import sys
    sys.path.insert(0, str(VN / "src/vascular_navigation/core"))
    from executable_refinement import SceneResources
    global _RES
    _RES = SceneResources.load(CASE)

    man = json.load(open(CADFR / "manifest.json", encoding="utf-8"))
    entries = [e for e in man["paths"] if e.get("status") == "ok"]
    # 非 default profile 比例（正式推理 summary）
    nondef = {}
    for f in glob.glob(str(BR / "brain_branch_*_summary.json")):
        d = json.load(open(f))
        b = os.path.basename(f).replace("_summary.json", "").replace("brain_", "")
        ac = (d.get("profile_finalizer") or {}).get("map_summary", {}).get("action_counts", {})
        n = sum(ac.values()) or 1
        nondef[b] = sum(v for k, v in ac.items() if k != "0") / n

    rows = []
    for e in entries:
        b = e["branch"]
        f_coarse = BR / f"{b}_coarse.npy"
        f_fixed = FIXED / f"{b}_fixed_ltto.npy"
        f_cadfr = CADFR / f"{b}_smoothed.npy"
        if not (f_coarse.is_file() and f_fixed.is_file() and f_cadfr.is_file()):
            continue
        Pc = smooth_10x(np.load(f_coarse).astype(float))
        Pf = smooth_10x(np.load(f_fixed).astype(float))
        Pa = np.load(f_cadfr).astype(float)
        mc, mf, ma = strict_metrics(Pc), strict_metrics(Pf), strict_metrics(Pa)
        # CA-DFR 与 Fixed 的实际差异（mm）
        d = cKDTree(Pf * 1000.0).query(Pa * 1000.0)[0]
        condA = bool(ma["pass"] and not mc["pass"])
        condB = bool(d.max() > 0.05)
        rows.append({
            "branch": b, "length_mm": round(ma["length_mm"], 2),
            "coarse_kmax": round(mc["kappa_max"], 3), "coarse_k99": round(mc["kappa_p99"], 3),
            "coarse_wall": round(mc["wall_min_mm"], 3), "coarse_pass": mc["pass"],
            "fixed_kmax": round(mf["kappa_max"], 3), "fixed_k99": round(mf["kappa_p99"], 3),
            "fixed_wall": round(mf["wall_min_mm"], 3), "fixed_pass": mf["pass"],
            "cadfr_kmax": round(ma["kappa_max"], 3), "cadfr_k99": round(ma["kappa_p99"], 3),
            "cadfr_wall": round(ma["wall_min_mm"], 3), "cadfr_pass": ma["pass"],
            "cadfr_vs_fixed_max_mm": round(float(d.max()), 3),
            "nondefault_profile_frac": round(float(nondef.get(b.replace("brain_", ""), 0.0)), 3),
            "condA_ca_feasible_coarse_not": condA,
            "condB_ca_differs_fixed": condB,
            "selected": False,
        })
    cand = [r for r in rows if r["condA_ca_feasible_coarse_not"] and r["condB_ca_differs_fixed"]]
    cand.sort(key=lambda r: r["length_mm"])
    sel = cand[:3]
    for r in rows:
        r["selected"] = any(r["branch"] == s["branch"] for s in sel)

    with open(OUT / "results/candidate_table.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    # 共同解剖路线 = 正式 structural（coarse）路线，未平滑，0.1 mm 重采样。
    # 四臂相对该路线的最大横向偏差 ≤0.71 mm，推进比例对路线选择不敏感。
    queries = []
    for s in sel:
        b = s["branch"]
        Pc_raw = np.load(BR / f"{b}_coarse.npy").astype(float) * 1000.0
        sC = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(Pc_raw, axis=0), axis=1))])
        qid = f"V4_{b.replace('brain_branch_', 'b')}"
        nq = max(2, int(round(sC[-1] / 0.1)) + 1)
        q = np.linspace(0, sC[-1], nq)
        Q = np.stack([np.interp(q, sC, Pc_raw[:, i]) for i in range(3)], axis=1)
        np.save(PATHS / f"route_{qid}.npy", Q.astype(np.float32))
        queries.append({
            "query_id": qid, "branch": b,
            "start_mm": [round(float(v), 4) for v in ICA],
            "goal_mm": [round(float(v), 4) for v in Pc_raw[-1]],
            "route_source": "formal coarse (structural) path, unsmoothed, 0.1 mm resampled",
            "centerline_length_mm": round(float(sC[-1]), 2),
            "branch_sequence": "",
            "route_file": f"paths/route_{qid}.npy",
            "route_sha256": hashlib.sha256((PATHS / f"route_{qid}.npy").read_bytes()).hexdigest()[:16],
            "selection_basis": "condA(CA feasible & Coarse not) + condB(CA != Fixed) + shortest 3",
            "arrival_criterion": "tip_goal_dist<=2.0mm AND projected_route_progress>=0.90",
        })
    man4 = {
        "generated": __import__("time").strftime("%Y-%m-%dT%H:%M:%S"),
        "protocol": "P_s: 10x Laplacian (alpha=0.5) applied identically to all four arms; "
                    "strict frozen evaluator (0.1 mm endpoint-preserving resample, kappa_max<=1.5, "
                    "ESDF>=0.2 mm, endpoint<=0.5 mm); no virtual obstacles",
        "candidate_pool": len(rows),
        "n_condA": sum(1 for r in rows if r["condA_ca_feasible_coarse_not"]),
        "n_condA_and_B": len(cand),
        "selected": [q["query_id"] for q in queries],
        "queries": queries,
    }
    json.dump(man4, open(OUT / "query_manifest.json", "w"), indent=1, ensure_ascii=False)
    with open(OUT / "query_manifest.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(queries[0].keys()))
        w.writeheader()
        w.writerows(queries)

    print(f"pool={len(rows)}  condA={man4['n_condA']}  condA&B={len(cand)}")
    print("selected:")
    for q in queries:
        print("  ", q["query_id"], q["branch"], "L=%.1f" % q["centerline_length_mm"],
              q["route_file"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
