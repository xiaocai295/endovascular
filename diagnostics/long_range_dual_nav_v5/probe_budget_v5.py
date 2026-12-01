"""v5 离线预算核查：复用**生产安全检测代码与真实运动学**，在 v4 失败帧上复算。

与 v4 的 `verify_stop_cause_v4.py` 不同，本脚本不再自行重建曲线段：
- 直接 `build_scene(...)` 取得真实 `InstrumentKinematics` 与半径剖面；
- 把 `failure_frames.npz` 里保存的 dofs 喂给 `kin.begin_substep`，调用
  `VesselSafetyV2/V4.__call__`（与运行完全相同的入口、排序键
  `global_material = xPointList + (xtip − length)`、采样与判据）。

核查项：
R1 原 4000 点预算在失败帧上必须复现 `capsule_sample_budget_exceeded`；
R2 新预算必须让同一帧的连续实体检查**跑完**，并给出最终安全结论；
R3 正常（无违规）子链在预算修改前后几何判定完全一致；
R4 真实穿壁（把构型沿法向压向壁面）仍必须拒绝；
R5 不可判定（开放边界网格）仍必须拒绝；
R6 棱边伪法向修正（v3→v4）对已保存构型的符号影响（逐点对照）。

输出：budget_check.json
"""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")

import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
RUN = ENDO / "diagnostics/long_range_dual_nav_v4/run_goal"
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
for p in (CAND, ENDO):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from scene import build_scene  # noqa: E402
import scene as _scene  # noqa: E402
import math  # noqa: E402
from vessel_safety_v2 import VesselSafetyV2, read_obj  # noqa: E402
from vessel_safety_v3 import SurfaceQueryV3  # noqa: E402
from vessel_safety_v4 import (SurfaceQueryV4, VesselSafetyV4,  # noqa: E402
                              HARD_CAP_SAMPLES, PER_SEGMENT_MAX_INTERNAL_SAMPLES,
                              TOTAL_COLLISION_POINTS)

DEVICE_PROFILE = "simplified_research_v1"
PHYSICS_PROFILE = "simplified_sphere_line_v1"
TOL = 0.02


def apply_tip_b():
    """与 runner 完全相同的 B 型尖端补丁（R=1.0 mm / 72°）。"""
    orig = _scene.resolve_devices

    def _patched(profile, _o=orig):
        d = _o(profile)
        g = d["micro_guidewire"]
        g["tip_radius"] = 1.0
        g["tip_angle_rad"] = math.radians(72.0)
        g["tip_length"] = g["tip_radius"] * g["tip_angle_rad"]
        g["straight_tip_length"] = g["tip_length"]
        return d

    _scene.resolve_devices = _patched


def brief(info: dict) -> dict:
    cc = info.get("capsule_check") or {}
    sa = (info.get("sphere_query") or {}).get("sign") or {}
    ref = info.get("continuous_refinement") or {}
    return {
        "ok": info.get("ok"),
        "reason": info.get("reason"),
        "n_active": info.get("n_active"),
        "min_surface_gap_mm": info.get("min_surface_gap"),
        "n_below_tol": info.get("n_below_tol"),
        "n_ambiguous": info.get("n_ambiguous"),
        "capsule_status": cc.get("status"),
        "capsule_reason": cc.get("reason"),
        "capsule_min_gap_mm": cc.get("min_gap"),
        "capsule_n_samples": cc.get("n_samples"),
        "capsule_n_segments_checked": cc.get("n_segments_checked"),
        "capsule_near_wall_segments": info.get("near_wall_segments"),
        "capsule_segment_total": info.get("segment_total"),
        "capsule_max_slack_mm": cc.get("max_slack_mm"),
        "capsule_stretch": cc.get("curve_stretch"),
        "capsule_budget": cc.get("sample_budget"),
        "refined_pass": info.get("capsule_refined_pass"),
        "refined_bound_mm": info.get("capsule_refined_bound_mm"),
        "refinement": {"all_passed": ref.get("all_passed"),
                       "bound_mm": ref.get("bound_mm"),
                       "n_segments": ref.get("n_segments"),
                       "outcome": ref.get("outcome")},
        "inactive_min_gap_mm": info.get("inactive_min_gap"),
        "sign": {k: sa.get(k) for k in (
            "n_face", "n_edge", "n_vertex", "n_ratio_below_threshold",
            "n_ray_inside", "n_flipped_vs_face_normal", "elapsed_s")},
        "timing_s": info.get("timing_s"),
    }


def frame_inputs(z, tag, kin):
    coll = np.asarray(z[f"{tag}_coll"], float)
    radii = np.asarray(z[f"{tag}_radii"], float)
    mapping = {
        "xPointList": np.asarray(z[f"{tag}_xPointList"], float),
        "idInstrument": np.asarray(z[f"{tag}_idInstrument"], int),
        "activated": np.asarray(z[f"{tag}_activated"], bool),
    }
    xtips = np.asarray(z[f"{tag}_xtips"], float)
    dofs = np.asarray(z[f"{tag}_dofs"], float)
    return coll, radii, xtips, mapping, dofs


def active_chain(coll, radii, xtips, mapping, profiles):
    ids = mapping["idInstrument"]
    xpl = mapping["xPointList"]
    act = mapping["activated"]
    lengths = np.array([float(p.length) for p in profiles])
    gm = xpl + (xtips[ids] - lengths[ids])
    order = np.flatnonzero(act)
    order = order[np.argsort(gm[order], kind="stable")]
    return order, gm


def main() -> None:
    t0 = time.time()
    out = {
        "purpose": "复用生产安全代码 + 真实运动学，复核 v4 失败帧的采样预算与判定",
        "budget_derivation": {
            "step_mm": 0.02,
            "n_per_segment_max": 16,
            "internal_points_per_segment_max": PER_SEGMENT_MAX_INTERNAL_SAMPLES,
            "n_collision_points_total": TOTAL_COLLISION_POINTS,
            "max_segments": TOTAL_COLLISION_POINTS - 1,
            "hard_cap_samples": HARD_CAP_SAMPLES,
        },
    }
    apply_tip_b()
    scene = build_scene(DEVICE_PROFILE, PHYSICS_PROFILE, wire_only=False,
                        seed=0, tol_mm=TOL, safety_step_mm=0.02)
    sim = scene.sim
    profiles = list(sim._radius_profiles)
    kin = sim._kinematics

    def build_tables(xtips_frame):
        """把器械插入长度设为该帧的真实值，重建 BeamInterpolation 表。

        不推进物理、不调用安全函数：只 reset + 一次 animate 让 C++ 侧写入
        curvAbsList / edgeList / lengthList / DOF 变换，再 refresh 到 Python。
        表只由插入长度决定（与 DOF 取值无关），随后用保存的 DOF 复算。
        """
        import Sofa
        ctrl = sim._instruments_combined.m_ircontroller
        ctrl.xtip.value = [float(v) for v in xtips_frame]
        ctrl.rotationInstrument.value = [0.0] * len(xtips_frame)
        ctrl.indexFirstNode.value = 0
        Sofa.Simulation.reset(sim.root)
        Sofa.Simulation.animate(sim.root, 0.003)
        kin.refresh(force_strings=True)
        return [int(t.n_beams) for t in kin.tables]
    out["scene"] = {"profiles": [{"name": p.name, "length_mm": float(p.length),
                                  "straight_length_mm": float(p.straight_length)}
                                 for p in profiles],
                    "n_dofs_expected": int(len(z_dofs := np.load(RUN / "failure_frames.npz")["after_dofs"])),
                    "build_s": time.time() - t0}
    z = np.load(RUN / "failure_frames.npz", allow_pickle=True)

    v2 = VesselSafetyV2(str(MESH), tol=TOL, step_mm=0.02, max_capsule_samples=4000)
    v4 = VesselSafetyV4(str(MESH), tol=TOL, step_mm=0.02)
    out["safety_config"] = {"v2_max_capsule_samples": int(v2.max_capsule_samples),
                            **v4.config_summary()}

    frames = {}
    for tag in ("before", "after"):
        coll, radii, xtips, mapping, dofs = frame_inputs(z, tag, kin)
        n_beams = build_tables(xtips)
        kin.begin_substep(dofs)
        ctx = {"profiles": profiles, "dofs": dofs, "kinematics": kin}
        # 用真实 DOF 复算尖端，核对表与 DOF 的组合是否与该帧一致
        tips = kin.tip_states(xtips, dofs)
        t = time.time(); i2 = v2(coll, radii, xtips, mapping, ctx); t2 = time.time() - t
        t = time.time(); i4 = v4(coll, radii, xtips, mapping, ctx); t4 = time.time() - t
        # 圆球查询级别对照（v3 与 v4 仅棱边伪法向定义不同）
        order, gm = active_chain(coll, radii, xtips, mapping, profiles)
        P = coll[order]
        sd3 = v4.query.signed_clearance(P, 0.02)[0]
        q3 = SurfaceQueryV3(v4.query.V, v4.query.F, "v3cmp")
        sd_v3 = q3.signed_clearance(P, 0.02)[0]
        dsd = np.abs(sd3 - sd_v3)
        frames[tag] = {
            "n_beams": n_beams,
            "tip_recon_mm": [list(map(float, np.round(tp["tip_pos_mm"], 6))) for tp in tips],
            "baseline_4000": brief(i2), "fixed_budget": brief(i4),
            "wall_s": {"baseline": t2, "fixed": t4},
            "sphere_sign_compare_v3_v4": {
                "n_points": int(len(P)),
                "n_sign_diff": int(np.sum(np.sign(sd3) != np.sign(sd_v3))),
                "max_abs_delta_mm": float(dsd.max()),
                "p99_abs_delta_mm": float(np.percentile(dsd, 99)),
            },
            "budget_audit": dict(v4._budget_audit),
        }
    out["frames"] = frames

    # ---------------- R3 正常子链：预算前后判定一致 ----------------
    coll, radii, xtips, mapping, dofs = frame_inputs(z, "after", kin)
    build_tables(xtips)
    kin.begin_substep(dofs)
    order, gm = active_chain(coll, radii, xtips, mapping, profiles)
    ids = mapping["idInstrument"]; xpl = mapping["xPointList"]
    P, R, G = coll[order], radii[order], gm[order]
    KSUB = 600
    sl = slice(0, KSUB + 1)
    gap4 = v4.query.signed_clearance(P[sl], 0.02)[0] - R[sl]
    info_dummy = {}
    ctx_cap = (P[sl], R[sl], G[sl], order[sl], gap4, profiles, xtips, ids, xpl, dofs, kin)
    cap2 = v2._capsule_check(*ctx_cap, dict())
    cap4 = v4._capsule_check(*ctx_cap, dict())
    out["R3_subset_invariance"] = {
        "n_segments": KSUB,
        "v2_4000": {k: cap2.get(k) for k in ("status", "reason", "min_gap", "n_samples",
                                             "n_segments_checked", "max_slack_mm")},
        "v4_budget": {k: cap4.get(k) for k in ("status", "reason", "min_gap", "n_samples",
                                               "n_segments_checked", "max_slack_mm")},
        "identical": bool(cap2.get("status") == cap4.get("status")
                          and cap2.get("reason") == cap4.get("reason")
                          and (cap2.get("min_gap") is None and cap4.get("min_gap") is None
                               or abs(float(cap2.get("min_gap")) - float(cap4.get("min_gap"))) < 1e-12)
                          and cap2.get("n_samples") == cap4.get("n_samples")),
        "budget_v2": int(v2.max_capsule_samples),
        "budget_v4": (cap4.get("sample_budget") or {}).get("budget"),
    }

    # ---------------- R4 真实穿壁仍拒绝 ----------------
    Q, d, cid = v4.query.closest(P)
    dirn = (Q - P) / np.maximum(d[:, None], 1e-12)
    P_bad = P + dirn * 0.25
    coll_bad = coll.copy(); coll_bad[order] = P_bad
    ib = v4(coll_bad, radii, xtips, {**mapping, "activated": mapping["activated"]}, 
            {"profiles": profiles, "dofs": dofs, "kinematics": kin})
    out["R4_violation_rejected"] = brief(ib)
    out["R4_violation_rejected"]["expected"] = "ok=False（sphere 或 capsule 违规，或精化后仍拒绝）"

    # ---------------- R5 不可判定仍拒绝 ----------------
    V, F = read_obj(str(MESH))
    import vtk  # noqa: F401
    # 以“最贴壁的点”为中心取局部开口片（P[0] 是近端，离壁 >1.5 mm 时取不到顶点）
    Qc, dc, _ = v4.query.closest(P)
    center = P[int(np.argmin(dc))]
    sub = (np.linalg.norm(V - center[None, :], axis=1) < 2.0)
    idx = np.flatnonzero(sub)
    if len(idx) > 50:
        remap = -np.ones(len(V), dtype=int)
        remap[idx] = np.arange(len(idx))
        Fm = F[np.all(remap[F] >= 0, axis=1)]
        Vo = V[idx]
        Fo = remap[Fm]
        q_open = SurfaceQueryV4(Vo, Fo, "open_patch")
        # 找到开口片的边界棱（只被 1 个面引用），在棱中点外侧 0.05 mm 取查询点
        from collections import defaultdict
        emap = defaultdict(list)
        for fi, tri in enumerate(Fo):
            for k in range(3):
                a, b = int(tri[k]), int(tri[(k + 1) % 3])
                emap[(min(a, b), max(a, b))].append(fi)
        bnd = [e for e, fs in emap.items() if len(fs) == 1]
        a, b = bnd[0]
        mid = 0.5 * (Vo[a] + Vo[b])
        nrm = np.cross(Vo[Fo[emap[bnd[0]][0]][1]] - Vo[Fo[emap[bnd[0]][0]][0]],
                       Vo[Fo[emap[bnd[0]][0]][2]] - Vo[Fo[emap[bnd[0]][0]][0]])
        nrm = nrm / max(np.linalg.norm(nrm), 1e-12)
        probe_pt = mid + 0.05 * nrm
        sd_o, amb_o, _ = q_open.signed_clearance(probe_pt[None, :], 0.02)
        # 消费方（安全层）必须把该点判为不可判定并拒绝
        v4_open = VesselSafetyV4(str(MESH), tol=TOL, step_mm=0.02)
        v4_open.query = q_open
        io = v4_open(probe_pt[None, :], np.array([0.1015]), xtips,
                     {"xPointList": np.array([float(xpl[order][0])]),
                      "idInstrument": np.array([0], dtype=int),
                      "activated": np.array([True])},
                     {"profiles": profiles, "dofs": dofs, "kinematics": kin})
        out["R5_undecidable_rejected"] = brief(io)
        out["R5_undecidable_rejected"].update({
            "n_open_faces": int(len(Fo)), "n_open_vertices": int(len(Vo)),
            "n_boundary_edges": int(len(bnd)),
            "query_ambiguous": bool(amb_o[0]),
            "query_sd_mm": float(sd_o[0]),
            "probe_point_mm": probe_pt.tolist()})
    else:
        out["R5_undecidable_rejected"] = {"skipped": True, "n_local_vertices": int(len(idx))}

    out["elapsed_s"] = time.time() - t0
    (HERE / "budget_check.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    print(json.dumps(out, ensure_ascii=False, indent=1, default=float))


if __name__ == "__main__":
    main()
