"""A01: 用真实碰撞网格离线复算失败帧的 LocalMinDistance 接触判定。

目的：判定 round5_fix_full 失败帧（子步 3549）的导丝尖端球在 SOFA 23.06
LocalMinDistance 的实际语义下是否会生成接触。不修改任何工程文件。

LMD 语义（SOFA v23.06 LocalMinDistance.cpp）：
  testIntersection(Triangle e2, Sphere e1):
      alpha,beta = 球心在三角面所在平面上的投影的重心坐标
      若 alpha < 1e-6 或 beta < 1e-6 或 alpha+beta > 0.999999 -> 无接触
      dist = |球心 - 投影点|；要求 dist < alarmDistance + r
      testValidity(e1, PQ) = True（球恒真）
      testValidity(e2, QP): 若 bothSide 则 True，否则要求 n·(P-Q) >= 0
  接触生成后 constraint 要求 dist >= r + contactDistance。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ENDO = Path(__file__).resolve().parents[3]
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
FRAMES = ENDO / "diagnostics/brain_first_bifurcation_navigation/results/round5_fix_full/failure_frames.npz"


def load_obj_triangles(path: Path):
    verts = []
    tris = []
    with open(path, "r") as f:
        for line in f:
            if line.startswith("v "):
                p = line.split()
                verts.append((float(p[1]), float(p[2]), float(p[3])))
            elif line.startswith("f "):
                p = line.split()[1:]
                idx = []
                for tok in p:
                    idx.append(int(tok.split("/")[0]) - 1)
                if len(idx) == 3:
                    tris.append(idx)
                elif len(idx) == 4:  # 保险：四边形拆三角
                    tris.append([idx[0], idx[1], idx[2]])
                    tris.append([idx[0], idx[2], idx[3]])
    return np.asarray(verts, dtype=np.float64), np.asarray(tris, dtype=np.int64)


def lmd_triangle_test(P, tri_pts, contact_distance, alarm_distance, r, both_side):
    """完全按 LocalMinDistance::testIntersection(Triangle, Sphere) 复算。

    返回 (valid, dist_to_plane, n_dot_QP, alpha, beta)
    """
    A, B, C = tri_pts
    AB = B - A
    AC = C - A
    AP = P - A
    a11 = AB @ AB
    a22 = AC @ AC
    a12 = AB @ AC
    det = a11 * a22 - a12 * a12
    if abs(det) < 1e-30:
        return False, np.inf, np.nan, np.nan, np.nan
    b1 = AP @ AB
    b2 = AP @ AC
    alpha = (b1 * a22 - b2 * a12) / det
    beta = (b2 * a11 - b1 * a12) / det
    if not (alpha >= 1e-6 and beta >= 1e-6 and alpha + beta <= 0.999999):
        return False, np.inf, np.nan, alpha, beta
    Q = A + AB * alpha + AC * beta
    PQ = Q - P          # computeIntersection: PQ = Q - P
    dist = float(np.linalg.norm(PQ))
    if dist >= alarm_distance + r:
        return False, dist, np.nan, alpha, beta
    QP = -PQ
    n = np.cross(AB, AC)
    n = n / max(np.linalg.norm(n), 1e-30)
    ndot = float(n @ QP)
    if (not both_side) and ndot < 0.0:
        return False, dist, ndot, alpha, beta
    return True, dist, ndot, alpha, beta


def closest_point_on_triangle(P, A, B, C):
    """真最近点（含顶点/边），Ericson 算法。"""
    AB = B - A
    AC = C - A
    AP = P - A
    d1 = AB @ AP
    d2 = AC @ AP
    if d1 <= 0 and d2 <= 0:
        return A, "vertexA"
    BP = P - B
    d3 = AB @ BP
    d4 = AC @ BP
    if d3 >= 0 and d4 <= d3:
        return B, "vertexB"
    vc = d1 * d4 - d3 * d2
    if vc <= 0 and d1 >= 0 and d3 <= 0:
        v = d1 / (d1 - d3)
        return A + AB * v, "edgeAB"
    CP = P - C
    d5 = AB @ CP
    d6 = AC @ CP
    if d6 >= 0 and d5 <= d6:
        return C, "vertexC"
    vb = d5 * d2 - d1 * d6
    if vb <= 0 and d2 >= 0 and d6 <= 0:
        w = d2 / (d2 - d6)
        return A + AC * w, "edgeAC"
    va = d3 * d6 - d5 * d4
    if va <= 0 and (d4 - d3) >= 0 and (d5 - d6) >= 0:
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return B + (C - B) * w, "edgeBC"
    denom = 1.0 / (va + vb + vc)
    v = vb * denom
    w = vc * denom
    return A + AB * v + AC * w, "interior"


def main():
    frames = np.load(FRAMES, allow_pickle=True)
    info = json.loads(str(frames["info_json"]))
    verts, tris = load_obj_triangles(MESH)
    print(f"mesh: {len(verts)} vertices, {len(tris)} triangles")
    centroids = verts[tris].mean(axis=1)
    tree = cKDTree(centroids)

    r = float(info["worst_radius"])
    cd = float(info["tol"])          # contactDistance = 0.02
    alarm = 0.5
    print(f"sphere radius={r} contactDistance={cd} alarmDistance={alarm}")

    report = {}
    for tag in ("before", "after"):
        coll = frames[f"{tag}_coll"]
        radii = frames[f"{tag}_radii"]
        xt = frames[f"{tag}_xtips"]
        idx = int(np.argmin([_min_gap_with_mesh(coll[i], radii[i], tree, verts, tris)
                             for i in range(max(0, len(coll) - 6), len(coll))])) \
              + max(0, len(coll) - 6)
        P = coll[idx]
        rr = radii[idx]
        cand = tree.query_ball_point(P, 1.2)
        print(f"\n[{tag}] point idx={idx} P={np.round(P,6)} r={rr} candidates={len(cand)}")
        rows = []
        best_true = (np.inf, None, None)
        for t in cand:
            tp = verts[tris[t]]
            valid, dist, ndot, alpha, beta = lmd_triangle_test(P, tp, cd, alarm, rr, both_side=False)
            cp, feat = closest_point_on_triangle(P, tp[0], tp[1], tp[2])
            dtrue = float(np.linalg.norm(cp - P))
            if dtrue < best_true[0]:
                best_true = (dtrue, t, feat)
            if dist < np.inf:
                rows.append({
                    "tri": int(t), "valid": bool(valid), "dist": float(dist),
                    "ndot": None if np.isnan(ndot) else float(ndot),
                    "alpha": float(alpha), "beta": float(beta),
                })
        rows.sort(key=lambda x: x["dist"])
        n_valid = sum(1 for x in rows if x["valid"])
        n_inside = sum(1 for x in rows if x["alpha"] >= 1e-6 and x["beta"] >= 1e-6
                       and x["alpha"] + x["beta"] <= 0.999999)
        print(f"  triangles whose plane-projection contains P: {n_inside}")
        print(f"  LMD-valid contacts (bothSide=False)        : {n_valid}")
        print(f"  true closest feature: tri={best_true[1]} feature={best_true[2]} "
              f"dist={best_true[0]:.6f}  solid_gap={best_true[0]-rr:+.6f}")
        for x in rows[:6]:
            print(f"    tri={x['tri']:6d} d={x['dist']:.6f} ndot={x['ndot']} "
                  f"a={x['alpha']:.4f} b={x['beta']:.4f} valid={x['valid']}")
        report[tag] = {
            "point_index": idx, "P": P.tolist(), "r": float(rr),
            "n_projection_inside": int(n_inside),
            "n_lmd_valid_bothSideFalse": int(n_valid),
            "true_closest": {"tri": int(best_true[1]), "feature": best_true[2],
                             "dist": float(best_true[0]),
                             "solid_gap": float(best_true[0] - rr)},
            "min_valid_dist": min([x["dist"] for x in rows if x["valid"]], default=None),
            "nearest_rows": rows[:12],
        }
    out = ENDO / "diagnostics/engineering_audit_v1/results/a01_lmd_contact_replay.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(f"\nwritten: {out}")


def _min_gap_with_mesh(P, r, tree, verts, tris, k=40):
    cand = tree.query_ball_point(P, 0.8)
    if not cand:
        return np.inf
    best = np.inf
    for t in cand:
        tp = verts[tris[t]]
        cp, _ = closest_point_on_triangle(P, tp[0], tp[1], tp[2])
        best = min(best, float(np.linalg.norm(cp - P)) - r)
    return best


if __name__ == "__main__":
    sys.exit(main())
