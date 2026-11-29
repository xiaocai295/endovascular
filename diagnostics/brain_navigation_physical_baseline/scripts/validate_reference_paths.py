"""用原始 CA-DFR 曲率工具复核 26 条 CA-DFR 路径（离线，只读）。

曲率工具来源：
  vascular_navigation/src/vascular_navigation/core/ltto_costs.py::estimate_R_kappa
  （三点外接圆半径；逐字复制，不在运行期 import vascular_navigation）
交叉核对：
  vascular_navigation/src/vascular_navigation/core/infer_path.py::_kappa_p95
  （Heron 面积法；原 physical_validation 用的 p95 定义，逐字复制）

同时计算：
  - 有符号壁距（碰撞 OBJ，法向朝内）/ 原始 STL 无符号最近距离
  - 起点/终点误差、目标分支覆盖率
  - 最近中心线分支序列
  - 局部切向连续性（相邻段夹角、每 mm 转角）
  - 重复点、跳点、采样间距

输出：
  results/reference_path_revalidation.csv
  results/reference_path_revalidation.json
"""
from __future__ import annotations

import csv
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
ENDO = BASE.parents[1]
sys.path.insert(0, str(BASE / "candidate_env"))
sys.path.insert(0, str(ENDO / "diagnostics/brain_geometry_baseline/scripts"))

import gbcommon as gb  # noqa: E402  （已验证的精确最近点查询）
from vessel_safety import VesselSafety  # noqa: E402

OUT = BASE / "results"
OUT.mkdir(parents=True, exist_ok=True)
CA = ENDO / "data/ica_paths/brain_ca_dfr"


# ---------------------------------------------------------------- 原始工具（逐字复制）
def estimate_R_kappa(points: np.ndarray) -> np.ndarray:
    """原 CA-DFR 曲率半径（mm）。来源 ltto_costs.py::estimate_R_kappa，单位为输入单位。"""
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f"estimate_R_kappa expects (N,3), got {pts.shape}")
    N = int(pts.shape[0])
    R = np.full((N,), np.inf, dtype=np.float64)
    if N < 3:
        return R
    p0 = pts[:-2]
    p1 = pts[1:-1]
    p2 = pts[2:]
    v01 = p1 - p0
    v12 = p2 - p1
    v02 = p2 - p0
    a = np.linalg.norm(v01, axis=1)
    b = np.linalg.norm(v12, axis=1)
    c = np.linalg.norm(v02, axis=1)
    EPS_LEN = 1e-9
    cross = np.cross(v01, v02)
    area2 = np.linalg.norm(cross, axis=1)
    valid = (a > EPS_LEN) & (b > EPS_LEN) & (c > EPS_LEN) & (area2 > 1e-12)
    Ri = np.full((N - 2,), 1e6, dtype=np.float64)
    Ri[valid] = (a[valid] * b[valid] * c[valid]) / np.maximum(2.0 * area2[valid], 1e-24)
    Ri[~np.isfinite(Ri)] = 1e6
    Ri[Ri <= 0.0] = 1e6
    R[1:-1] = Ri
    R[0] = R[1]
    R[-1] = R[-2]
    return R


def kappa_p95_heron(pts: np.ndarray) -> float:
    """原 physical_validation 的 p95 曲率（Heron 面积法，1/mm）。逐字复制。"""
    ks = []
    for i in range(1, pts.shape[0] - 1):
        p0, p1, p2 = pts[i - 1], pts[i], pts[i + 1]
        a = float(np.linalg.norm(p1 - p0))
        b = float(np.linalg.norm(p2 - p1))
        c = float(np.linalg.norm(p2 - p0))
        if min(a, b, c) <= 0.0:
            raise ValueError("curvature evaluation encountered duplicate points")
        s = 0.5 * (a + b + c)
        area_sq = s * (s - a) * (s - b) * (s - c)
        if area_sq < -1e-24:
            raise RuntimeError("curvature triangle has invalid negative area")
        if area_sq <= 1e-24:
            ks.append(0.0)
        else:
            area = float(np.sqrt(area_sq))
            radius = (a * b * c) / (4.0 * area)
            ks.append(1.0 / radius / 1e3)
    return float(np.percentile(np.asarray(ks), 95))


def arclen(P):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])


def tangent_angles(P):
    seg = np.diff(P, axis=0)
    ln = np.linalg.norm(seg, axis=1)
    ok = ln > 1e-9
    u = seg[ok] / ln[ok, None]
    dot = np.clip(np.einsum("ij,ij->i", u[1:], u[:-1]), -1, 1)
    return np.degrees(np.arccos(dot)), ln


def main():
    t0 = time.time()
    man = json.load(open(CA / "manifest.json"))
    paths = man["paths"]
    print(f"[{time.strftime('%H:%M:%S')}] paths={len(paths)}", flush=True)

    bj = json.load(open(ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"))
    pts_all, bids = [], []
    branch_center = {}
    for b in bj["branches"]:
        P = np.asarray(b["coordinates"], float)
        bid = int(b["name"].split("_")[-1])
        branch_center[bid] = P
        pts_all.append(P)
        bids += [bid] * len(P)
    pts_all = np.vstack(pts_all)
    bids = np.asarray(bids)
    tree = cKDTree(pts_all)
    insertion = np.array([57.28, 86.30, 5.91])

    safety = VesselSafety(ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj")
    print(f"[{time.strftime('%H:%M:%S')}] collision locator ready "
          f"({safety.n_faces} faces)", flush=True)
    raw_q = None
    try:
        Vr, Fr = gb.read_binary_stl(ENDO / "data/brain/raw/brain_vascular.stl")
        Vw, Fw = gb.weld(Vr, Fr)
        raw_q = gb.SurfaceQuery(Vw, Fw, "raw")
        print(f"[{time.strftime('%H:%M:%S')}] raw STL locator ready "
              f"({len(Fr)} faces, welded {len(Vw)} verts)", flush=True)
    except Exception as exc:
        print(f"raw STL unavailable: {exc}", flush=True)

    rows = []
    for e in paths:
        P = np.load(ENDO / e["out"]).astype(np.float64) * 1000.0
        s = arclen(P)
        seg = np.diff(P, axis=0)
        seglen = np.linalg.norm(seg, axis=1)
        # 原工具以 m 为输入：R 为 m，再 /1e3 得到 1/mm（与 ltto_costs 用法一致）
        R_m = estimate_R_kappa(P / 1000.0)
        kappa = (1.0 / np.maximum(R_m, 1e-12)) / 1e3
        k = int(np.argmax(kappa))
        sd = safety.query.signed_clearance(P)
        d_raw = None
        if raw_q is not None:
            _, d_raw, _ = raw_q.closest(P)
        ang, _ = tangent_angles(P)
        # 只统计有意义长度的段（>0.05mm），避免近重复点造成假转角
        m = seglen[:-1] > 0.05
        turn_per_mm = (ang[m] / np.maximum(seglen[:-1][m], 1e-9)) if m.any() else np.array([0.0])
        _, idx = tree.query(P)
        ids = bids[idx]
        seq = [int(ids[0])]
        for v in ids[1:]:
            if v != seq[-1]:
                seq.append(int(v))
        bid_target = int(e["branch"].split("_")[-1])
        goal = np.asarray(e["goal_mm"], float)
        rows.append({
            "branch": e["branch"],
            "units": "m->mm",
            "n_points": int(len(P)),
            "length_mm": round(float(s[-1]), 4),
            "spacing_p50_mm": round(float(np.median(seglen)), 6),
            "spacing_max_mm": round(float(seglen.max()), 6),
            "n_duplicate_points": int((seglen < 1e-6).sum()),
            "n_jump_segments_gt_5p50": int((seglen > 5 * np.median(seglen)).sum()),
            # 原工具曲率
            "kappa_max_orig_1_per_mm": round(float(kappa.max()), 6),
            "kappa_max_index": k,
            "kappa_max_arc_mm": round(float(s[k]), 4),
            "kappa_max_point": [round(float(v), 4) for v in P[k]],
            "kappa_p95_orig_1_per_mm": round(kappa_p95_heron(P / 1000.0), 6),
            "kappa_p95_orig_radius_p95": round(float(np.percentile(kappa, 95)), 6),
            # 壁距
            "wall_min_coll_signed_mm": round(float(sd.min()), 4),
            "wall_min_coll_index": int(np.argmin(sd)),
            "wall_min_coll_arc_mm": round(float(s[np.argmin(sd)]), 4),
            "wall_max_coll_signed_mm": round(float(sd.max()), 4),
            "wall_min_raw_unsigned_mm": (round(float(d_raw.min()), 4) if d_raw is not None else None),
            # 起终点/拓扑
            "start_err_mm": round(float(np.linalg.norm(P[0] - insertion)), 4),
            "goal_err_vs_manifest_mm": round(float(np.linalg.norm(P[-1] - goal)), 4),
            "branch_sequence": "->".join(map(str, seq)),
            "target_branch_reached": bool(bid_target in seq),
            "end_nearest_branch": int(bids[tree.query(P[-1])[1]]),
            # 切向
            "tangent_angle_p95_deg": round(float(np.percentile(ang, 95)), 4),
            "tangent_angle_max_deg": round(float(ang.max()), 4),
            "turn_per_mm_p99_deg": round(float(np.percentile(turn_per_mm, 99)), 4),
            "turn_per_mm_max_deg": round(float(turn_per_mm.max()), 4),
            "conservative_decision": None,
        })
        r = rows[-1]
        kappa_ok = r["kappa_max_orig_1_per_mm"] <= 1.5
        wall_ok = r["wall_min_coll_signed_mm"] >= 0.2
        start_ok = r["start_err_mm"] <= 0.5
        goal_ok = r["goal_err_vs_manifest_mm"] <= 1.0
        topo_ok = r["target_branch_reached"]
        cons_ok = (kappa_ok and wall_ok and start_ok and goal_ok and topo_ok
                   and r["n_duplicate_points"] == 0)
        r["kappa_max_within_1p5"] = bool(kappa_ok)
        r["wall_ok"] = bool(wall_ok)
        r["start_ok"] = bool(start_ok)
        r["goal_ok"] = bool(goal_ok)
        r["topology_ok"] = bool(topo_ok)
        if cons_ok:
            r["conservative_decision"] = "FULL_REUSE"
        elif kappa_ok and wall_ok and start_ok and topo_ok:
            r["conservative_decision"] = "ENTRY_REUSE"
        elif wall_ok and start_ok:
            r["conservative_decision"] = "ENTRY_ONLY_KAPPA_EXCEEDED"
        else:
            r["conservative_decision"] = "RETIRE"
        print(f"{e['branch']:20s} kappa_max={r['kappa_max_orig_1_per_mm']:.3f}@{r['kappa_max_arc_mm']:.1f}mm "
              f"p95={r['kappa_p95_orig_1_per_mm']:.3f} wall={r['wall_min_coll_signed_mm']:+.3f} "
              f"start={r['start_err_mm']:.3f} goal={r['goal_err_vs_manifest_mm']:.3f} "
              f"seq={r['branch_sequence']} -> {r['conservative_decision']}", flush=True)

    with open(OUT / "reference_path_revalidation.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    summary = {
        "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "source_manifest": str(CA / "manifest.json"),
        "kappa_tool": "vascular_navigation ltto_costs.estimate_R_kappa (three-point circumradius, copied)",
        "kappa_p95_tool": "vascular_navigation infer_path._kappa_p95 (Heron, copied)",
        "kappa_limit_1_per_mm": 1.5,
        "wall_limit_mm": 0.2,
        "n_paths": len(rows),
        "n_kappa_max_within_limit": sum(r["kappa_max_within_1p5"] for r in rows),
        "n_kappa_max_exceeded": sum(not r["kappa_max_within_1p5"] for r in rows),
        "decisions": {k: sum(r["conservative_decision"] == k for r in rows)
                      for k in ("FULL_REUSE", "ENTRY_REUSE", "ENTRY_ONLY_KAPPA_EXCEEDED", "RETIRE")},
        "rows": rows,
    }
    (OUT / "reference_path_revalidation.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({k: v for k, v in summary.items() if k != "rows"},
                     ensure_ascii=False, indent=1), flush=True)
    print(f"done {time.time() - t0:.1f}s", flush=True)


if __name__ == "__main__":
    main()
