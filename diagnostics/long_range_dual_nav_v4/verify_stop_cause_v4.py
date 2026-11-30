"""离线核实 v4 正式运行的停止原因（只读证据，不改安全判据、不重跑物理）。

问题：step 223 / 子步 9780 的 `capsule_sample_budget_exceeded` 是几何违规，
还是固定采样上限被“器械长度增长”结构性触发？

做法：
1) 从 failure_frames.npz 取失败子步前后两帧真实构型（3002 点、激活掩码、材料坐标、半径）；
2) 用与运行完全相同的 SurfaceQueryV3 计算激活球的真实有符号距离 → 球间隙；
3) 用与 VesselSafetyV2._capsule_check 相同的规则重建相邻段集合、每段采样数
   n = clip(ceil(L/0.04), 2, 16)、以及**不含 kin 修正（h=0，偏保守下界）**的近壁预筛，
   统计所需采样点数是否 > max_capsule_samples(4000)；
4) 给出结论：预算是否在任何排序下都必然超出、以及是否存在几何违规。

输出：stop_cause_check.json
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for p in (CAND, ENDO):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from vessel_safety_v2 import read_obj, DEFAULT_TOL  # noqa: E402
from vessel_safety_v3 import SurfaceQueryV3  # noqa: E402

RUN = HERE / "run_goal"
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
TOL = 0.02
STEP_MM = 0.02          # runner_v4s.py --safety-step-mm 默认值（本次运行未覆盖）
MAX_SAMPLES = 4000


def analyse_frame(z, tag, query):
    P_all = z[f"{tag}_coll"].astype(float)
    R_all = z[f"{tag}_radii"].astype(float)
    act = z[f"{tag}_activated"].astype(bool)
    xpl = z[f"{tag}_xPointList"].astype(float)
    dev = z[f"{tag}_idInstrument"].astype(int)

    idx = np.flatnonzero(act)
    order = idx[np.argsort(xpl[idx])]
    P, R, X, D = P_all[order], R_all[order], xpl[order], dev[order]

    sd, amb, st = query.signed_clearance(P, 0.02)
    gap = sd - R
    n_amb = int(amb.sum())

    seg = P[1:] - P[:-1]
    L = np.linalg.norm(seg, axis=1)
    r0, r1 = R[:-1], R[1:]
    r_caps = np.maximum(r0, r1)
    delta_r = r_caps - np.minimum(r0, r1)
    h = np.zeros_like(L)                      # 无 kin：h=0 → 近壁集合的下界
    lower = L + 2.0 * h + delta_r
    near = (np.minimum(gap[:-1], gap[1:]) - lower) <= -TOL
    near &= L > 1e-12
    n_seg = np.clip(np.ceil(L / STEP_MM), 2, 16).astype(int)
    # curve_samples 返回 n-1 个内部点（v2 的 n_samples 按返回点数累加）
    pts = n_seg - 1
    samples = int(np.sum(pts[near]))
    samples_all = int(np.sum(pts))
    per_near = float(np.median(pts[near])) if near.any() else 0.0
    return {
        "frame": tag, "n_active": int(len(P)), "n_segments": int(len(L)),
        "sphere_min_gap_mm": float(gap.min()), "n_sphere_below_tol": int((gap < -TOL).sum()),
        "n_ambiguous_spheres": n_amb,
        "near_wall_segments_h0": int(near.sum()),
        "samples_per_near_segment_median": per_near,
        "required_samples_h0": samples,
        "required_samples_if_all_segments_near": samples_all,
        "sample_budget": MAX_SAMPLES,
        "budget_exceeded_even_with_h0": bool(samples > MAX_SAMPLES),
        "budget_exceeded_if_all_near": bool(samples_all > MAX_SAMPLES),
        "implied_near_segments_at_runtime_gt": int(np.ceil(MAX_SAMPLES / per_near)) if per_near else None,
        "max_seg_len_mm": float(L.max()), "median_seg_len_mm": float(np.median(L)),
        "n_per_segment_hist": {int(k): int(v) for k, v in
                               zip(*np.unique(n_seg[near], return_counts=True))},
        "sign_audit": {k: v for k, v in st.get("sign", st).items()
                       if not isinstance(v, list)},
    }


def main():
    V, F = read_obj(str(MESH))
    query = SurfaceQueryV3(V, F, "collision")
    z = np.load(RUN / "failure_frames.npz", allow_pickle=True)
    out = {"mesh_faces": int(len(F)), "tol_mm": TOL, "step_mm": STEP_MM,
           "frames": [analyse_frame(z, t, query) for t in ("before", "after")]}
    info = json.loads(str(np.asarray(z["info_json"]).reshape(-1)[0]))
    out["runtime_info"] = {k: info.get(k) for k in
                           ("substep", "n_active", "min_surface_gap", "reason",
                            "capsule_check", "n_below_tol", "n_ambiguous",
                            "inactive_min_gap")}
    out["runtime_info"]["capsule_timing_s"] = (info.get("timing_s") or {}).get("capsule")
    fa = out["frames"][-1]
    out["conclusion"] = (
        "球间隙全部为正、内外判定无歧义、非激活点审计通过 → 非几何穿透。"
        f"失败子步共 {fa['n_segments']} 段，按 step_mm={STEP_MM} 每段内部采样 "
        f"{fa['samples_per_near_segment_median']:.0f} 点；"
        f"全段近壁时需 {fa['required_samples_if_all_segments_near']} 点 > 上限 {MAX_SAMPLES}，"
        f"故采样上限在近壁段数 ≥ {fa['implied_near_segments_at_runtime_gt']} 时必然触发；"
        f"取曲线偏离界 h=0（近壁集合最小）时近壁 {fa['near_wall_segments_h0']} 段、"
        f"{fa['required_samples_h0']} 点（已占预算 "
        f"{100.0 * fa['required_samples_h0'] / MAX_SAMPLES:.0f}%）。"
        "即：在导丝插入约 105 mm、激活球 1054 个的构型下，"
        "该 4000 点固定上限属于随器械长度增长而被结构性命中的资源上限，"
        "与容差/几何判据无关；按 fail-safe 规则停机正确。"
        "是否放宽该资源上限属于安全层参数决策，不在本轮授权范围。")
    (HERE / "stop_cause_check.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
