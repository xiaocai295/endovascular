"""J3 异常最小化取证：只用已有运行数据 + 独立几何计算，不重跑轨迹。

输出 `j3_forensics.json`：
1. J3 三支的局部方向与夹角（显式向量、正确符号）；
2. 异常末步导丝尖端的有符号球-壁间隙（独立 SurfaceQuery 复算）；
3. 78 mm 检查点处真实导丝远端构型（从碰撞点云反算）：轴、横向占用、钩头方向、贴壁间隙；
4. 异常前若干步尖端的独立间隙演化；
5. 最大安全推进 vs 含异常子步最大推进。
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

PRIOR = HERE.parent / "long_range_dual_nav_v1"
RUN = PRIOR / "run1"
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
BRANCHES = ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
WIRE_R = 0.1015


def load_mesh_obj(path):
    V, F = [], []
    with open(path, encoding="utf-8", errors="ignore") as fh:
        for line in fh:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                idx = [int(t.split("/")[0]) - 1 for t in line.split()[1:4]]
                F.append(idx)
    return np.asarray(V, float), np.asarray(F, int)


def unit(v):
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def ang(a, b):
    return float(np.degrees(np.arccos(np.clip(np.dot(unit(a), unit(b)), -1, 1))))


def main():
    from vessel_safety_v2 import SurfaceQuery
    d = json.loads((RUN / "run_nav.json").read_text())
    S = d["summary"]
    recs = [r for r in d["records"] if r["step"] >= 0]
    z = np.load(RUN / "run_nav.npz", allow_pickle=True)
    B = {b["name"]: b for b in json.loads(BRANCHES.read_text())["branches"]}

    def P(n):
        return np.asarray(B[n]["coordinates"], float)

    # ---------- 1. J3 局部几何（显式向量） ----------
    j3 = P("brain_branch_131")[-1]
    into131 = unit(P("brain_branch_131")[-2] - P("brain_branch_131")[-1])
    into141 = unit(P("brain_branch_141")[-2] - P("brain_branch_141")[-1])
    into154 = unit(P("brain_branch_154")[0] - P("brain_branch_154")[1])  # 到达 J3 的行进方向
    geo = {
        "J3_mm": j3.tolist(),
        "incoming_from_154": into154.tolist(),
        "into_131": into131.tolist(),
        "into_141": into141.tolist(),
        "turn_incoming_to_131_deg": ang(into154, into131),
        "turn_incoming_to_141_deg": ang(into154, into141),
        "angle_between_131_and_141_deg": ang(into131, into141),
        "note": "方向均指向“离开 J3 进入该支”的正方向；转角 = 入射方向与该方向夹角，越小越顺",
    }

    # ---------- 2. 网格与独立间隙 ----------
    V, F = load_mesh_obj(MESH)
    q = SurfaceQuery(V, F, "collision")

    def gap(p):
        sd = float(q.signed_clearance_simple(np.asarray(p, float)[None, :])[0])
        return sd, sd - WIRE_R

    tail = recs[-12:]
    traj = []
    for r in tail:
        sd, g = gap(r["tip_pos_mm"])
        traj.append({"step": int(r["step"]), "mode": r["mode"],
                     "arc_mm": round(float(r["arc_mm"]), 3),
                     "tip_mm": [round(float(x), 3) for x in r["tip_pos_mm"]],
                     "signed_clearance_mm": round(sd, 4),
                     "sphere_gap_if_at_tip_mm": round(g, 4),
                     "recorded_min_gap_mm": r["safety"].get("min_surface_gap")})

    # 末步尖端沿切向回溯 0..1.5 mm 的独立间隙剖面（找穿透位置）
    last = recs[-1]
    tip = np.asarray(last["tip_pos_mm"], float)
    tan = unit(last["tip_tangent"])
    prof = []
    for back in np.arange(0.0, 1.55, 0.1):
        p = tip - back * tan
        sd, g = gap(p)
        prof.append({"back_mm": round(float(back), 2),
                     "point": [round(float(x), 3) for x in p],
                     "signed_clearance_mm": round(sd, 4), "gap_mm": round(g, 4)})

    # ---------- 3. 78 mm 检查点真实导丝远端构型 ----------
    dist = None
    key = None
    for k in z.files:
        if k.startswith("cp_") and k.endswith("_coll"):
            key = k
            name = k[len("cp_"):-len("_coll")]
            if name == "arc_78mm":
                break
    coll = z["cp_arc_78mm_coll"]
    ids = z["cp_arc_78mm_ids"]
    act = z["cp_arc_78mm_active"]
    xpl = z["cp_arc_78mm_xpl"]
    sel = act & (ids == 0)
    o = np.argsort(xpl[sel])
    W = coll[sel][o]
    Wx = xpl[sel][o]
    tip_w = W[-1]
    # 远端 8 mm 的轴：取尖端后方 6-8 mm 两点
    i8 = int(np.searchsorted(Wx, Wx[-1] - 8.0))
    i6 = int(np.searchsorted(Wx, Wx[-1] - 6.0))
    i5 = int(np.searchsorted(Wx, Wx[-1] - 5.0))
    axis = unit(W[i5] - W[i8])
    off = tip_w - W[i5]
    off_perp = off - float(np.dot(off, axis)) * axis
    lateral_free = float(np.linalg.norm(off_perp))
    # 远端 2.5 mm（预弯段）内相对轴的最大横向偏移
    i_pre = int(np.searchsorted(Wx, Wx[-1] - 2.5))
    seg = W[i_pre:]
    devs = []
    for p in seg:
        d = p - W[i_pre]
        d = d - float(np.dot(d, axis)) * axis
        devs.append(float(np.linalg.norm(d)))
    # 逐点贴壁间隙
    sdseg = q.signed_clearance_simple(seg)
    shape = {
        "checkpoint": "arc_78mm",
        "n_wire_points": int(sel.sum()),
        "tip_mm": [round(float(x), 3) for x in tip_w],
        "shaft_axis": [round(float(x), 4) for x in axis],
        "tip_lateral_offset_mm": round(lateral_free, 4),
        "prebend_2p5mm_max_lateral_dev_mm": round(max(devs) if devs else float("nan"), 4),
        "hook_dir": [round(float(x), 4) for x in unit(off_perp)] if lateral_free > 1e-6 else None,
        "min_sphere_gap_distal_mm": round(float(np.min(sdseg) - WIRE_R), 4),
        "n_distal_points_below_tol": int(np.sum(sdseg - WIRE_R < -0.02)),
        "distal_profile": [
            {"xpl": round(float(Wx[i_pre + j]), 2),
             "gap_mm": round(float(sdseg[j] - WIRE_R), 4)} for j in range(len(seg))],
    }

    out = {
        "junction_geometry": geo,
        "anomaly": {
            "substep": 7694,
            "n_substeps": S["n_substeps"],
            "reason": "sphere_solid_gap_below_tol",
            "recorded_min_surface_gap_mm": S["min_surface_gap_all_substeps_mm"],
            "n_substeps_below_tol": S["n_substeps_below_minus_tol"],
            "n_outside_wall": last["safety"].get("n_outside_wall"),
            "independent_check_at_tip": {
                "signed_clearance_mm": round(float(gap(tip)[0]), 4),
                "sphere_gap_if_sphere_at_tip_mm": round(float(gap(tip)[1]), 4),
            },
            "tip_mm": [round(float(x), 3) for x in tip],
            "tip_tangent": [round(float(x), 4) for x in tan],
            "final_arc_mm": round(float(last["arc_mm"]), 3),
            "max_arc_mm": round(float(S["max_arc_mm"]), 3),
            "max_arc_before_anomaly_mm": round(float(max(
                r["arc_mm"] for r in recs if r["step"] < last["step"])), 3),
        },
        "tip_gap_trajectory_last12": traj,
        "tip_backwards_profile_at_anomaly": prof,
        "wire_distal_shape_at_78mm": shape,
    }
    (PRIOR / "j3_forensics.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))

    print(json.dumps(geo, ensure_ascii=False, indent=1))
    print(json.dumps(out["anomaly"], ensure_ascii=False, indent=1))
    print("---- tip gap last 12 ----")
    for r in traj:
        print(r)
    print("---- backwards profile ----")
    for r in prof:
        print(r)
    print("---- distal shape @78mm ----")
    print({k: v for k, v in shape.items() if k != "distal_profile"})
    print("min distal gap", min(x["gap_mm"] for x in shape["distal_profile"]))


if __name__ == "__main__":
    main()
