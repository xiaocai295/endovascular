"""几何量统一审计：把任务 JSON 的 turn_to_target_deg 与“参考路径偏折角”分开定义。

问题（任务 §3.3）：branch_137 的 J3 在报告中出现 37.5°，而任务 JSON 写 156.03°。
本脚本用同一份 branches.json / 参考路径，按**可复现的显式定义**逐项计算：

  theta_route(delta)   参考路径在分叉弧长前后 delta mm 的切线夹角（规划路线偏折，仅平滑
                       中心线上的“该走多少度”）
  theta_branch(ls)     入射支“行进方向”与目标支“行进方向”的夹角，弦长 ls（真实支轴）
  theta_comp(ls)       目标支与竞争支行进方向夹角
  R_local              ±2 mm 内目标支中心线半径的最小值 / 均值

行进方向一律以“从分叉点向外”为正向（入射支取反向），并对靠近分叉的端点做弦长平滑，
因此不会像任务 JSON 的 oriented_dir(n_pts=3) 那样受端点 0.5 mm 内的离散噪声影响。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "repositories/stEVE_bench"))
sys.path.insert(0, str(ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"))

from reference_path import Polyline, _arc_lengths, _curvature, _tangents  # noqa: E402

TASK = ROOT / "diagnostics/practical_long_range_navigation_v3/tasks/task_A_branch_137.json"
BR = ROOT / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
REF = ROOT / "data/ica_paths/brain_ca_dfr/brain_branch_137_smoothed.npy"


def load_branches() -> dict:
    d = json.loads(BR.read_text())
    out = {}
    for b in d["branches"]:
        p = np.asarray(b["coordinates"], float)
        r = np.asarray(b["radii"], float) if b.get("radii") is not None else None
        out[b["name"]] = (p, r)
    return out


def dir_away(points: np.ndarray, jp: np.ndarray, chord: float) -> np.ndarray:
    """从分叉点向外的行进方向：取距 jp 最近的端点，向支内延伸 chord mm 的弦方向。"""
    d0 = float(np.linalg.norm(points[0] - jp))
    d1 = float(np.linalg.norm(points[-1] - jp))
    seq = points if d0 <= d1 else points[::-1]
    s = _arc_lengths(seq)
    k = int(np.searchsorted(s, chord, side="left"))
    k = int(np.clip(k, 1, len(seq) - 1))
    v = seq[k] - seq[0]
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.zeros(3)


def route_tangent(ref: Polyline, arc: float, delta: float, side: int) -> np.ndarray:
    lo, hi = (arc - delta, arc) if side < 0 else (arc, arc + delta)
    lo = max(0.0, lo)
    hi = min(float(ref.length), hi)
    m = (ref.s >= lo) & (ref.s <= hi)
    if int(m.sum()) < 2:
        i = int(np.clip(np.searchsorted(ref.s, arc), 1, len(ref.s) - 1))
        return np.asarray(ref.tangents[i], float)
    v = np.asarray(ref.points[m][-1] - ref.points[m][0], float)
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.asarray(ref.tangents[min(len(ref.s) - 1,
                                                             int(np.searchsorted(ref.s, arc)))], float)


def ang(a, b) -> float:
    return float(np.degrees(np.arccos(float(np.clip(np.dot(a, b), -1.0, 1.0)))))


def main() -> None:
    task = json.loads(TASK.read_text())
    branches = load_branches()
    arr = np.load(REF).astype(float) * 1000.0
    s = _arc_lengths(arr)
    ref = Polyline("b137", arr, s, _tangents(arr), _curvature(arr, s))

    out = {"schema": "geometry_audit_v1",
           "definitions": {
               "theta_route_deg": "参考路径弧长 s-delta 与 s+delta 处的单位切向夹角（规划路线偏折）",
               "theta_branch_deg": "入射支行进方向(取反)与目标支行进方向的夹角，弦长 ls",
               "theta_comp_deg": "目标支与竞争支行进方向夹角，弦长 ls",
               "R_local_mm": "±2 mm 内目标支中心线半径最小/均值",
               "turn_to_target_deg(task_json)": "select_paths.oriented_dir(n_pts=3) 的端点弦，"
                                                "受支端点离散噪声影响，不等于路线偏折",
           },
           "junctions": {}}

    for j in task["junctions"]:
        name = j["name"]
        arc = float(j["arc_on_reference_mm"])
        jp = np.asarray(j["point_mm"], float)
        inc = j["incoming_branch"]
        tgt = j["outgoing_branch"]
        comps = j.get("competitors") or []
        rec = {"arc_mm": arc, "incoming": inc, "target": tgt, "competitors": comps,
               "task_json_turn_to_target_deg": j.get("turn_to_target_deg"),
               "task_json_competitor_angles_deg": j.get("competitor_angles_deg"),
               "theta_route_deg": {}, "theta_branch_deg": {},
               "theta_comp_deg": {}, "theta_incoming_vs_competitor_deg": {},
               "R_local_mm": {}}
        for delta in (1.0, 2.0, 4.0, 6.0):
            tin = route_tangent(ref, arc, delta, -1)
            tout = route_tangent(ref, arc, delta, +1)
            rec["theta_route_deg"][f"{delta:g}"] = ang(tin, tout)
        for ls in (1.0, 2.0, 4.0, 6.0):
            din = -dir_away(branches[inc][0], jp, ls)   # 入射支行进方向
            dtg = dir_away(branches[tgt][0], jp, ls)
            rec["theta_branch_deg"][f"{ls:g}"] = ang(din, dtg)
            for c in comps:
                dc = dir_away(branches[c][0], jp, ls)
                rec["theta_comp_deg"].setdefault(c, {})[f"{ls:g}"] = ang(dtg, dc)
                rec["theta_incoming_vs_competitor_deg"].setdefault(c, {})[f"{ls:g}"] = \
                    ang(din, dc)
        # 目标支局部半径（沿支中心线，距分叉点 ±2 mm）
        p, r = branches[tgt]
        if r is not None and len(r) == len(p):
            d = np.linalg.norm(p - jp, axis=1)
            m = d <= 2.0
            if int(m.sum()) >= 1:
                rec["R_local_mm"] = {"min": float(np.min(r[m])), "mean": float(np.mean(r[m])),
                                     "n": int(m.sum())}
        for c in comps:
            p, r = branches[c]
            if r is not None and len(r) == len(p):
                d = np.linalg.norm(p - jp, axis=1)
                m = d <= 2.0
                if int(m.sum()) >= 1:
                    rec.setdefault("R_competitor_mm", {})[c] = {
                        "min": float(np.min(r[m])), "mean": float(np.mean(r[m]))}
        out["junctions"][name] = rec

    (HERE / "analysis/geometry_audit.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")

    print(f"{'J':4s} {'arc':>7s} | {'task_json':>9s} | theta_route(deg) 1/2/4/6mm | "
          f"theta_branch 1/2/4/6mm | theta_comp 2mm")
    for name, r in out["junctions"].items():
        tr = "/".join(f"{r['theta_route_deg'][k]:.1f}" for k in ("1", "2", "4", "6"))
        tb = "/".join(f"{r['theta_branch_deg'][k]:.1f}" for k in ("1", "2", "4", "6"))
        tc = ",".join(f"{c}:{v['2']:.1f}" for c, v in r["theta_comp_deg"].items())
        print(f"{name:4s} {r['arc_mm']:7.3f} | {r['task_json_turn_to_target_deg']:9.2f} | "
              f"{tr:24s} | {tb:22s} | {tc}")
        print(f"     R_local={r['R_local_mm']}  R_comp={r.get('R_competitor_mm')}")


if __name__ == "__main__":
    main()
