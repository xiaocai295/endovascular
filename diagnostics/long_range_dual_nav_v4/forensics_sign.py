"""v4 前置取证：修正 v3 取证中的 5 处口径问题，并核实网格拓扑与方向一致性。

只读，不修改任何历史结果。输出：
- diagnostics/long_range_dual_nav_v4/forensics_sign.json

必须回答：
1) 同一查询点到两个候选面的真实距离（v3 误用了“两个查询点各自最近距离之差”）；
2) 真实面法向点积（v3 只比较了 sd 的符号）；
3) 不预设 1e-3 mm 触发阈值，改为报告可观测的几何量（面距差、法向夹角、
   是否位于两面之间、两面是否共边/共点）；
4) 失败子步 1 个 Python 器械归属差异 + 9.955 mm 材料坐标差异是否涉及失败球，
   并区分真实映射错误与已知边界重建口径差异；
5) 失败子步自身的连续实体保守界（应为 −0.012104 mm，而不是全程最小 −0.7926）。
另核实：网格闭合性、面方向一致性、局部非流形、射线终点确实在网格外部。
"""
from __future__ import annotations

import json
import sys
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
V3 = ENDO / "diagnostics/long_range_dual_nav_v3"
for p in (CAND, ENDO):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from vessel_safety_v2 import SurfaceQuery, polydata, read_obj  # noqa: E402
from collision_radius import DeviceProfile, compute_collision_distribution  # noqa: E402
import vtk  # noqa: E402

MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
RUN = V3 / "run_goal"
OUT = HERE / "forensics_sign.json"


def closest_on_triangle(p, a, b, c):
    """Ericson 最近点算法；返回 (q, dist)。"""
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = ab @ ap, ac @ ap
    if d1 <= 0 and d2 <= 0:
        q = a
    else:
        bp = p - b
        d3, d4 = ab @ bp, ac @ bp
        if d3 >= 0 and d4 <= d3:
            q = b
        else:
            vc = d1 * d4 - d3 * d2
            if vc <= 0 and d1 >= 0 and d3 <= 0:
                v = d1 / (d1 - d3)
                q = a + v * ab
            else:
                cp = p - c
                d5, d6 = ab @ cp, ac @ cp
                if d6 >= 0 and d5 <= d6:
                    q = c
                else:
                    vb = d5 * d2 - d1 * d6
                    if vb <= 0 and d2 >= 0 and d6 <= 0:
                        w = d2 / (d2 - d6)
                        q = a + w * ac
                    else:
                        va = d3 * d6 - d5 * d4
                        if va <= 0 and (d4 - d3) >= 0 and (d5 - d6) >= 0:
                            w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
                            q = b + w * (c - b)
                        else:
                            den = 1.0 / (va + vb + vc)
                            v, w = vb * den, vc * den
                            q = a + ab * v + ac * w
    return q, float(np.linalg.norm(p - q))


def mesh_topology(V, F):
    """闭合性 / 方向一致性 / 重复面 / 非流形。"""
    nf = len(F)
    tri = V[F]
    # 有向边
    de = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    df = np.tile(np.arange(nf), 3)
    key = np.sort(de, axis=1)
    order = np.lexsort((key[:, 1], key[:, 0]))
    key_s = key[order]
    de_s = de[order]
    df_s = df[order]
    uniq, inv, cnt = np.unique(key_s, axis=0, return_inverse=True, return_counts=True)
    hist = Counter(cnt.tolist())
    # 方向一致性：同一无向边被两个面以相同方向使用时为不一致
    opp = 0
    same = 0
    checked = 0
    start = 0
    n = len(key_s)
    while start < n:
        end = start + 1
        while end < n and np.array_equal(key_s[end], key_s[start]):
            end += 1
        if end - start == 2:
            checked += 1
            if np.array_equal(de_s[start], de_s[start + 1]):
                same += 1
            else:
                opp += 1
        start = end
    # 重复面（同一组顶点）
    fkey = np.sort(F, axis=1)
    fo = np.lexsort((fkey[:, 2], fkey[:, 1], fkey[:, 0]))
    fk = fkey[fo]
    dup = int(np.sum(np.all(fk[1:] == fk[:-1], axis=1)))
    # 退化面
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    return {
        "n_vertices": int(len(V)), "n_faces": int(nf),
        "edge_face_count_histogram": {str(k): int(v) for k, v in sorted(hist.items())},
        "n_boundary_edges(single_face)": int(hist.get(1, 0)),
        "n_nonmanifold_edges(>2)": int(sum(v for k, v in hist.items() if k > 2)),
        "n_manifold_edges": int(hist.get(2, 0)),
        "orientation_checked_edges": int(checked),
        "orientation_consistent_edges": int(opp),
        "orientation_inconsistent_edges": int(same),
        "duplicate_faces": dup,
        "degenerate_faces(area<1e-12)": int(np.sum(area < 1e-12)),
        "area_total_mm2": float(area.sum()),
        "bbox_min": V.min(axis=0).tolist(), "bbox_max": V.max(axis=0).tolist(),
        "is_watertight": bool(hist.get(1, 0) == 0 and sum(v for k, v in hist.items() if k > 2) == 0),
        "orientable_consistent": bool(same == 0),
    }


def local_mesh(V, F, P, radius=2.0):
    cen = V[F].mean(axis=1)
    idx = np.flatnonzero(np.linalg.norm(cen - P[None, :], axis=1) < radius)
    if len(idx) == 0:
        return None
    tri = V[F[idx]]
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]),
                                axis=1)
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-30)
    # 局部边重复情况
    de = np.concatenate([F[idx][:, [0, 1]], F[idx][:, [1, 2]], F[idx][:, [2, 0]]])
    key = np.sort(de, axis=1)
    uq, cnt = np.unique(key, axis=0, return_counts=True)
    return {
        "n_faces_within_2mm": int(len(idx)),
        "local_boundary_edges": int(np.sum(cnt == 1)),
        "local_nonmanifold_edges": int(np.sum(cnt > 2)),
        "local_area_mm2": float(area.sum()),
        "local_normal_mean": nrm.mean(axis=0).tolist(),
        "local_face_ids": idx[:20].tolist(),
    }


def mapping_recompute(V3RUN, before, after):
    pre = json.loads((V3RUN / "preflight.json").read_text())
    rp = pre["physics"] if False else None
    meta = json.loads((V3RUN / "run_nav.json").read_text())["summary"]["meta"]
    profs = []
    for p in meta["radius_profiles"]:
        profs.append(DeviceProfile(name=p["name"], length=float(p["length"]),
                                   straight_length=float(p["straight_length"]),
                                   radius=float(p["radius"]),
                                   radius_extremity=float(p["radius_extremity"]),
                                   key_points=tuple(float(x) for x in p["key_points"]),
                                   num_edges_collis=tuple(int(x) for x in p["num_edges_collis"])))
    out = {}
    for tag, fr in (("before", before), ("after", after)):
        xt = np.asarray(fr["xtips"], float)
        py = compute_collision_distribution(profs, xt)
        xpl = np.asarray(fr["xpl"], float)
        ids = np.asarray(fr["ids"], int)
        act = np.asarray(fr["activated"], bool)
        n = min(len(xpl), len(py["x_local"]))
        dx = np.abs(xpl[:n] - py["x_local"][:n])
        iid = ids[:n] != py["instrument"][:n]
        k = int(np.argmax(dx))
        out[tag] = {
            "n_points": int(len(xpl)), "n_python": int(len(py["x_local"])),
            "max_abs_xpl_diff_mm": float(dx.max()),
            "argmax_index": k, "argmax_xpl": float(xpl[k]),
            "argmax_python_xpl": float(py["x_local"][k]),
            "argmax_active": bool(act[k]) if k < len(act) else None,
            "argmax_python_id": int(py["instrument"][k]),
            "argmax_cpp_id": int(ids[k]),
            "n_id_mismatch": int(iid.sum()),
            "id_mismatch_indices": np.flatnonzero(iid)[:20].tolist(),
            "id_mismatch_active": [bool(act[i]) for i in np.flatnonzero(iid)[:20]],
            "id_mismatch_xpl": [float(xpl[i]) for i in np.flatnonzero(iid)[:20]],
            "idx2957": {
                "cpp_xpl": float(xpl[2957]) if len(xpl) > 2957 else None,
                "py_xpl": float(py["x_local"][2957]) if len(py["x_local"]) > 2957 else None,
                "diff": float(abs(xpl[2957] - py["x_local"][2957]))
                if len(py["x_local"]) > 2957 else None,
                "cpp_id": int(ids[2957]), "py_id": int(py["instrument"][2957]),
                "active": bool(act[2957]),
            },
        }
    return out


def main():
    z = np.load(RUN / "failure_frames.npz", allow_pickle=True)
    info = json.loads(str(z["info_json"]))
    cb = np.asarray(z["before_coll"], float)
    ca = np.asarray(z["after_coll"], float)
    idx = int(info["worst_global_index"])
    Pa, Pb = ca[idx], cb[idx]
    V, F = read_obj(str(MESH))
    q = SurfaceQuery(V, F, "v4forensics")
    Qa, da, cida = q.closest(Pa[None, :])
    Qb, db, cidb = q.closest(Pb[None, :])
    Qa, da, cida = Qa[0], float(da[0]), int(np.asarray(cida).reshape(-1)[0])
    Qb, db, cidb = Qb[0], float(db[0]), int(np.asarray(cidb).reshape(-1)[0])

    # 1) 同一查询点到两个候选面的真实距离（2x2）
    fa, fb = cida, cidb
    def d_to(face, P):
        tri = V[F[face]]
        qq, dd = closest_on_triangle(P, tri[0], tri[1], tri[2])
        return qq, dd
    qa_fa, d_fa = d_to(fa, Pa)
    qa_fb, d_fb = d_to(fb, Pa)
    qb_fa, d_fa_b = d_to(fa, Pb)
    qb_fb, d_fb_b = d_to(fb, Pb)
    # 2) 真实法向点积
    na, nb = q.face_normals[fa], q.face_normals[fb]
    dot = float(np.dot(na, nb))
    # 3) 可观测几何量
    side_a_fa = float(np.dot(Pa - qa_fa, na))
    side_a_fb = float(np.dot(Pa - qa_fb, nb))
    side_b_fa = float(np.dot(Pb - qb_fa, na))
    side_b_fb = float(np.dot(Pb - qb_fb, nb))
    shares_vertex = bool(len(set(F[fa].tolist()) & set(F[fb].tolist())) > 0)
    cen_a, cen_b = V[F[fa]].mean(axis=0), V[F[fb]].mean(axis=0)
    gap_between_faces_mm = float(np.linalg.norm(cen_a - cen_b))
    # 4) 射线：300mm 终点 + 终点确实在外部（超出 bbox）
    pd = polydata(V, F)
    obb = vtk.vtkOBBTree()
    obb.SetDataSet(pd)
    obb.BuildLocator()
    bmin, bmax = V.min(axis=0), V.max(axis=0)
    diag = float(np.linalg.norm(bmax - bmin))

    def rays(P, n=16, L=300.0, seed=1):
        rng = np.random.default_rng(seed)
        cnts, ends_out = [], []
        for _ in range(n):
            d = rng.normal(size=3)
            d /= np.linalg.norm(d)
            e = P + d * L
            pts = vtk.vtkPoints()
            cells = vtk.vtkIdList()
            obb.IntersectWithLine(list(P), list(e), pts, cells)
            cnts.append(int(pts.GetNumberOfPoints()))
            ends_out.append(bool(np.all(e < bmin) or np.all(e > bmax)
                                 or np.linalg.norm(e - P) > diag + 1.0))
        return cnts, ends_out
    ra, ea = rays(Pa)
    rb, eb = rays(Pb)
    # 5) 失败子步自身胶囊界
    rows = list(__import__("csv").DictReader(open(RUN / "safety_trace.csv")))
    row = rows[7403]
    capsule_row = {"substep": row["substep"], "capsule_min_gap": row["capsule_min_gap"],
                   "max_slack_mm": row["max_slack_mm"],
                   "curve_stretch": row["curve_stretch"],
                   "n_below_tol": row["n_below_tol"],
                   "adjacent_spacing_max_mm": row["adjacent_spacing_max_mm"]}
    cap_all = [(i, float(r["capsule_min_gap"])) for i, r in enumerate(rows)
               if r["capsule_min_gap"] not in ("", "None")]
    cap_min_i, cap_min = min(cap_all, key=lambda t: t[1])
    out = {
        "failing_index": idx,
        "same_query_point_distances": {
            "note": "同一查询点到两个候选面的真实最近距离（修正 v3 口径）",
            "after_to_faceA(101655)": d_fa, "after_to_faceB(102773)": d_fb,
            "after_dist_diff_mm": abs(d_fa - d_fb),
            "before_to_faceA": d_fa_b, "before_to_faceB": d_fb_b,
            "before_dist_diff_mm": abs(d_fa_b - d_fb_b),
            "nearest_face_after": fa, "nearest_face_before": fb,
        },
        "true_normal_dot": {"dot": dot,
                            "angle_deg": float(np.degrees(np.arccos(np.clip(dot, -1, 1))))},
        "side_signs": {
            "after_vs_faceA": side_a_fa, "after_vs_faceB": side_a_fb,
            "before_vs_faceA": side_b_fa, "before_vs_faceB": side_b_fb},
        "face_geometry": {
            "shares_vertex": shares_vertex,
            "centroid_distance_mm": gap_between_faces_mm,
            "faceA_vertices": V[F[fa]].tolist(), "faceB_vertices": V[F[fb]].tolist(),
            "faceA_area_mm2": float(q.face_areas[fa]), "faceB_area_mm2": float(q.face_areas[fb]),
        },
        "rays": {
            "after_counts": ra, "after_endpoints_outside": ea,
            "before_counts": rb, "before_endpoints_outside": eb,
            "after_inside_votes": f"{sum(c % 2 for c in ra)}/{len(ra)}",
            "before_inside_votes": f"{sum(c % 2 for c in rb)}/{len(rb)}",
            "ray_length_mm": 300.0, "mesh_diag_mm": diag},
        "mesh": mesh_topology(V, F),
        "local_mesh": local_mesh(V, F, Pa, 2.0),
        "capsule_at_failing_substep": capsule_row,
        "capsule_min_over_all_substeps": {"index": int(cap_min_i), "value": cap_min},
        "mapping_recompute": mapping_recompute(
            RUN, {"xtips": np.asarray(z["before_xtips"], float),
                  "xpl": np.asarray(z["before_xPointList"], float),
                  "ids": np.asarray(z["before_idInstrument"], int),
                  "activated": np.asarray(z["before_activated"], bool)},
            {"xtips": np.asarray(z["after_xtips"], float),
             "xpl": np.asarray(z["after_xPointList"], float),
             "ids": np.asarray(z["after_idInstrument"], int),
             "activated": np.asarray(z["after_activated"], bool)}),
    }
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(out, ensure_ascii=False, indent=1)[:6000])


if __name__ == "__main__":
    main()
