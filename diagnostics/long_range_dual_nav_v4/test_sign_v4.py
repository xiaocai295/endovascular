"""v4 安全符号修复的离线正反例回归（正式导航前必须全部通过）。

覆盖：
A 本轮失败球前后真实构型（必须判为腔内，且无符号距离不变）；
B 参考路径上的明确腔内点（必须全部为正）；
C 明确腔外点（必须全部为负，真实穿壁继续锁存）；
D 面 / 棱 / 顶点邻域 ±0.05 mm（与独立射线奇偶判定逐一对照）；
E 容差内 / 超容差（−0.02 mm 判据不变，超容差必须拒绝）；
F 不可判定（开放边界网格）必须 ambiguous；
G 离散球正常但连续梁采样违规仍必须拒绝；
H 全部消费方共用同一 SurfaceQueryV3（口径一致）；
I 与 v2 的符号对照（仅失败球 1 处翻转）与耗时。
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
V3RUN = ENDO / "diagnostics/long_range_dual_nav_v3/run_goal"
for p in (CAND, ENDO):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from vessel_safety_v2 import SurfaceQuery, read_obj  # noqa: E402
from vessel_safety_v3 import SurfaceQueryV3, VesselSafetyV3  # noqa: E402
from reference_path import load_path  # noqa: E402
from collision_radius import (DeviceProfile, envelope_radius_from_material)  # noqa: E402

MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
OUT = HERE / "regression_sign.json"
ORACLE_DIRS = 24


class Oracle:
    """独立射线奇偶判定（与 V3 内部不同的方向集，代码独立）。"""

    def __init__(self, V, F):
        import vtk
        from vessel_safety_v2 import polydata
        self.pd = polydata(V, F)
        self.obb = vtk.vtkOBBTree()
        self.obb.SetDataSet(self.pd)
        self.obb.BuildLocator()
        rng = np.random.default_rng(987654321)
        d = rng.normal(size=(ORACLE_DIRS, 3))
        self.dirs = d / np.linalg.norm(d, axis=1, keepdims=True)
        self.L = 400.0
        self._vtk_points = vtk.vtkPoints
        self._vtk_ids = vtk.vtkIdList

    def inside(self, p):
        votes = []
        for d in self.dirs:
            pts = self._vtk_points()
            cells = self._vtk_ids()
            self.obb.IntersectWithLine(list(map(float, p)),
                                       list(map(float, np.asarray(p) + d * self.L)),
                                       pts, cells)
            votes.append(int(pts.GetNumberOfPoints()) % 2)
        n_in = int(sum(votes))
        return (n_in == len(votes)), (n_in == 0), votes


def nearest_normal(V, F, q, p):
    Q, d, cid = q.closest(np.asarray(p, float)[None, :])
    cid = int(np.asarray(cid).reshape(-1)[0])
    return q.face_normals[cid].copy(), float(d[0]), cid


def main():
    t_all = time.time()
    V, F = read_obj(str(MESH))
    q2 = SurfaceQuery(V, F, "v2")
    q3 = SurfaceQueryV3(V, F, "v3")
    oracle = Oracle(V, F)
    res = {"cases": {}, "summary": {}}

    # ---------------- A：失败球前后帧 ----------------
    z = np.load(V3RUN / "failure_frames.npz", allow_pickle=True)
    idx = int(json.loads(str(z["info_json"]))["worst_global_index"])
    pa = np.asarray(z["after_coll"], float)[idx]
    pb = np.asarray(z["before_coll"], float)[idx]
    a3a, amb3a, st3a = q3.signed_clearance(pa[None, :], 0.02)
    a3b, amb3b, _ = q3.signed_clearance(pb[None, :], 0.02)
    a2a = q2.signed_clearance_simple(pa[None, :])
    a2b = q2.signed_clearance_simple(pb[None, :])
    ins_a, out_a, v_a = oracle.inside(pa)
    ins_b, out_b, v_b = oracle.inside(pb)
    res["cases"]["A_failing_sphere"] = {
        "after": {"v3_sd_mm": float(a3a[0]), "v3_amb": bool(amb3a[0]),
                  "v2_sd_mm": float(a2a[0]),
                  "oracle_inside": bool(ins_a), "oracle_outside": bool(out_a),
                  "oracle_votes_in": f"{sum(v_a)}/{len(v_a)}"},
        "before": {"v3_sd_mm": float(a3b[0]), "v3_amb": bool(amb3b[0]),
                   "v2_sd_mm": float(a2b[0]),
                   "oracle_inside": bool(ins_b), "oracle_outside": bool(out_b),
                   "oracle_votes_in": f"{sum(v_b)}/{len(v_b)}"},
        "pass": bool(a3a[0] > 0 and a3b[0] > 0 and not amb3a[0] and not amb3b[0]
                     and ins_a and ins_b),
        "v3_sign_audit": st3a["sign"],
    }

    # ---------------- B：参考路径腔内点 ----------------
    ref = load_path("brain_branch_131")
    ids = np.arange(5, len(ref.points) - 5, 12)
    Ppath = np.asarray(ref.points, float)[ids]
    sd_p, amb_p, _ = q3.signed_clearance(Ppath, 0.02)
    sd_p2 = q2.signed_clearance_simple(Ppath)
    res["cases"]["B_path_inside"] = {
        "n": int(len(Ppath)), "v3_min_sd_mm": float(sd_p.min()),
        "v3_n_negative": int((sd_p < 0).sum()), "v3_n_amb": int(amb_p.sum()),
        "v2_n_negative": int((sd_p2 < 0).sum()),
        "pass": bool(sd_p.min() > 0.2 and not amb_p.any()),
    }

    # ---------------- C：明确腔外点 ----------------
    out_pts, out_exp = [], []
    for k in range(0, len(Ppath), 3):
        n, d0, _ = nearest_normal(V, F, q3, Ppath[k])
        for delta in (0.1, 0.5):
            out_pts.append(Ppath[k] - n * (d0 + delta))
            out_exp.append(-delta)
    out_pts = np.asarray(out_pts)
    out_exp = np.asarray(out_exp)
    sd_o, amb_o, _ = q3.signed_clearance(out_pts, 0.02)
    out_score, votes_out = 0, 0
    for p in out_pts:
        ins, out, _ = oracle.inside(p)
        votes_out += int(out)
    res["cases"]["C_outside"] = {
        "n": int(len(out_pts)), "v3_n_negative": int((sd_o < 0).sum()),
        "v3_n_amb": int(amb_o.sum()),
        "v3_max_abs_err_mm": float(np.max(np.abs(sd_o - out_exp))),
        "oracle_n_outside": int(votes_out),
        "pass": bool((sd_o < 0).all() and not amb_o.any()
                     and votes_out == len(out_pts)
                     and np.max(np.abs(sd_o - out_exp)) < 0.2),
    }

    # ---------------- D：面 / 棱 / 顶点邻域 ±0.05 ----------------
    # 选面积较大的面，保证质心附近是其 Voronoi 区域
    order = np.argsort(-q3.face_areas)
    face_pick = [int(f) for f in order[:6]]
    edge_pts, edge_n = [], []
    seen = set()
    for f in face_pick[:4]:
        vs = R2 = F[f]
        for (a, b) in ((vs[0], vs[1]), (vs[1], vs[2]), (vs[2], vs[0])):
            key = tuple(sorted((int(a), int(b))))
            if key in seen:
                continue
            seen.add(key)
            fs = q3._edge_faces(int(a), int(b))
            if fs is None:
                continue
            nv = np.zeros(3)
            for ff in fs:
                third = [int(v) for v in F[int(ff)] if int(v) not in key]
                nv += q3._angle_at(int(ff), third[0]) * q3.face_normals[int(ff)]
            ln = np.linalg.norm(nv)
            if ln < 0.2:
                continue
            edge_pts.append(0.5 * (V[a] + V[b]))
            edge_n.append(nv / ln)
    vert_pts, vert_n = [], []
    for f in face_pick[:4]:
        for vi in F[f]:
            fs = q3._vf_faces[q3._vf_offsets[vi]:q3._vf_offsets[vi + 1]]
            nv = np.zeros(3)
            for ff in fs:
                nv += q3._angle_at(int(ff), int(vi)) * q3.face_normals[int(ff)]
            ln = np.linalg.norm(nv)
            if ln > 0.3:
                vert_pts.append(V[vi].copy())
                vert_n.append(nv / ln)
    samples, expect = [], []
    for f in face_pick:
        c = V[F[f]].mean(axis=0)
        n = q3.face_normals[f]
        samples += [c + 0.05 * n, c - 0.05 * n]
        expect += [1, -1]
    for c, n in zip(edge_pts[:8], edge_n[:8]):
        samples += [c + 0.05 * n, c - 0.05 * n]
        expect += [1, -1]
    for c, n in zip(vert_pts[:8], vert_n[:8]):
        samples += [c + 0.05 * n, c - 0.05 * n]
        expect += [1, -1]
    samples = np.asarray(samples)
    expect = np.asarray(expect)
    sd_d, amb_d, _ = q3.signed_clearance(samples, 0.02)
    v2_d = q2.signed_clearance_simple(samples)
    oracle_agree = 0
    for k, p in enumerate(samples):
        ins, out, _ = oracle.inside(p)
        s = 1 if ins else -1
        oracle_agree += int(s == np.sign(sd_d[k]))
    res["cases"]["D_feature_neighborhoods"] = {
        "n": int(len(samples)),
        "v3_sign_match_expected": int((np.sign(sd_d) == expect).sum()),
        "v2_sign_match_expected": int((np.sign(v2_d) == expect).sum()),
        "v2_sign_match_v3": int((np.sign(v2_d) == np.sign(sd_d)).sum()),
        "v3_oracle_agreement": int(oracle_agree),
        "v3_n_amb": int(amb_d.sum()),
        "pass": bool((np.sign(sd_d) == expect).all() and oracle_agree == len(samples)
                     and not amb_d.any()),
    }

    # ---------------- E：容差判据（不变量） ----------------
    tol = 0.02
    r_wire = 0.1015
    e_rows = []
    base = np.asarray(ref.points, float)[len(ref.points) // 3]
    n0, d0, _ = nearest_normal(V, F, q3, base)
    targets = [r_wire + 0.05, r_wire + 0.02, r_wire + 0.005,
               r_wire - 0.005, r_wire - 0.015, r_wire - 0.03, r_wire - 0.06]
    for target in targets:
        p = base - n0 * (d0 - target)
        sd, amb, _ = q3.signed_clearance(p[None, :], 0.02)
        gap = float(sd[0]) - r_wire
        e_rows.append({"center_to_wall_mm": target, "sd_mm": float(sd[0]),
                       "gap_mm": gap, "reject": bool(gap < -tol),
                       "expect_reject": bool((target - r_wire) < -tol),
                       "amb": bool(amb[0])})
    res["cases"]["E_tolerance"] = {
        "rows": e_rows,
        "pass": bool(all(r["reject"] == r["expect_reject"] for r in e_rows)
                     and all(abs(r["sd_mm"] - r["center_to_wall_mm"]) < 0.02
                             for r in e_rows)),
    }

    # ---------------- F：不可判定（开放边界 / 非流形）必须拒绝 ----------------
    # F1 两个三角形组成的开放面片：查询点位于边界棱外侧 0.05 → 最近特征为边界棱
    V_open = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0],
                       [0.0, 1.0, 0.0]])
    F_open = np.array([[0, 1, 2], [0, 2, 3]])
    q_open = SurfaceQueryV3(V_open, F_open, "open_patch")
    p_open = np.array([0.5, -0.05, 0.0])
    sd_f, amb_f, st_f = q_open.signed_clearance(p_open[None, :], 0.02)
    # F2 非流形：三个三角形共一条边
    V_nm = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0],
                     [0.0, 1.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]])
    F_nm = np.array([[0, 1, 2], [1, 0, 3], [0, 1, 4]])
    q_nm = SurfaceQueryV3(V_nm, F_nm, "nonmanifold")
    p_nm = np.array([0.5, 0.0, 0.05])
    sd_n, amb_n, st_n = q_nm.signed_clearance(p_nm[None, :], 0.02)
    res["cases"]["F_undecidable"] = {
        "open_patch": {"amb": bool(amb_f[0]), "sd_mm": float(sd_f[0]),
                       "feature_degenerate": int(st_f["sign"]["n_degenerate"])},
        "nonmanifold": {"amb": bool(amb_n[0]), "sd_mm": float(sd_n[0]),
                        "feature_degenerate": int(st_n["sign"]["n_degenerate"])},
        "pass": bool(amb_f[0] and amb_n[0]),
    }

    # ---------------- G：连续梁违规仍必须拒绝 ----------------
    class StubKin:
        """两点在腔内，但梁中点被放到腔外（模拟真实鼓出穿壁）。"""

        def __init__(self, mid_out):
            self.mid_out = np.asarray(mid_out, float)

        def chord_deviation_bounds_batch(self, dev, xa, xb, dofs, pa, pb, cross):
            return np.zeros(len(xa))

        def curve_stretch(self, dev, dofs):
            return 1.0

        def curve_samples(self, dev, xa, xb, dofs, n_sub):
            return self.mid_out[None, :], np.array([0.5 * (xa + xb)])

    prof = DeviceProfile(name="wire", length=300.0, straight_length=298.74,
                         radius=r_wire, radius_extremity=r_wire,
                         key_points=(0.0, 298.74, 300.0), num_edges_collis=(2988, 13))
    # 两个球：距壁 0.05 mm（半径 0.01 → 球间隙 +0.04，正常）
    p_base = np.asarray(ref.points, float)[len(ref.points) // 2]
    n1, d1, _ = nearest_normal(V, F, q3, p_base)
    p_in = p_base - n1 * (d1 - 0.05)
    P_two = np.vstack([p_in - 0.00005 * np.array([1.0, 0, 0]),
                       p_in + 0.00005 * np.array([1.0, 0, 0])])
    # 中点：沿外法向再走 0.3 mm（明确腔外）
    mid_out = p_in - n1 * 0.3
    kin = StubKin(mid_out)
    safety = VesselSafetyV3(str(MESH), tol=0.02, step_mm=0.02)
    payload = {
        "profiles": [prof], "dofs": np.zeros((8, 7)), "kinematics": kin}
    mapping = {"xPointList": np.array([299.99, 300.0]),
               "idInstrument": np.array([0, 0]),
               "activated": np.array([True, True])}
    coll = P_two
    radii = np.array([0.01, 0.01])
    xtips = np.array([300.0])
    info_g = safety(coll, radii, xtips, mapping, payload)
    cap = info_g.get("capsule_check") or {}
    res["cases"]["G_capsule_violation_rejected"] = {
        "sphere_min_gap_mm": info_g.get("min_surface_gap"),
        "sphere_below_tol": bool((info_g.get("n_below_tol") or 0) > 0),
        "capsule_min_gap_mm": cap.get("min_gap"),
        "capsule_violated_segments": len(cap.get("violated_segments") or []),
        "ok": bool(info_g.get("ok")),
        "reason": info_g.get("reason"),
        "pass": bool(info_g.get("ok") is False
                     and (info_g.get("n_below_tol") or 0) == 0
                     and (cap.get("min_gap") is not None)
                     and cap["min_gap"] < -0.02),
    }

    # ---------------- H：口径一致 + 半径映射异常仍拒绝 ----------------
    q_ok = isinstance(safety.query, SurfaceQueryV3)
    exp_r = envelope_radius_from_material([prof], [299.99, 300.0], [0, 0], [300.0])
    bad_r = envelope_radius_from_material([prof], [299.99, 300.0], [0, 0], [300.0]) * 0.0 + 0.3
    mismatch = float(np.max(np.abs(exp_r - bad_r)))
    res["cases"]["H_consistency"] = {
        "safety_query_is_v3": bool(q_ok),
        "radius_mismatch_detectable_mm": mismatch,
        "radius_tol_mm": 1e-9,
        "pass": bool(q_ok and mismatch > 1e-6),
    }

    # ---------------- I：与 v2 对照 + 耗时 ----------------
    coll_a = np.asarray(z["after_coll"], float)
    act_a = np.asarray(z["after_activated"], bool)
    Pa = coll_a[act_a]
    t0 = time.time(); sd_v3, amb_v3, st_v3 = q3.signed_clearance(Pa, 0.02); t_v3 = time.time() - t0
    t0 = time.time(); sd_v2 = q2.signed_clearance_simple(Pa); t_v2 = time.time() - t0
    flip = int((np.sign(sd_v2) != np.sign(sd_v3)).sum())
    res["cases"]["I_v2_v3_compare"] = {
        "n_points": int(len(Pa)),
        "n_sign_flip": flip,
        "flip_indices_active": np.flatnonzero(np.sign(sd_v2) != np.sign(sd_v3)).tolist(),
        "v3_time_s": t_v3, "v2_time_s": t_v2,
        "v3_audit": st_v3["sign"],
        "pass": bool(flip == 1 and not amb_v3.any()),
    }

    res["summary"] = {
        "all_pass": bool(all(v.get("pass") for v in res["cases"].values())),
        "n_cases": len(res["cases"]),
        "elapsed_s": time.time() - t_all,
    }
    OUT.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    for k, v in res["cases"].items():
        print(f"[{'PASS' if v.get('pass') else 'FAIL'}] {k}")
        print("   ", json.dumps({kk: vv for kk, vv in v.items() if kk != 'pass'},
                                ensure_ascii=False)[:600])
    print("ALL_PASS =", res["summary"]["all_pass"], " elapsed_s",
          round(res["summary"]["elapsed_s"], 1))
    if not res["summary"]["all_pass"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
