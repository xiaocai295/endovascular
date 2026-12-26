"""离线信号回放（只读，不产生动作）：从归档 run_nav.json 重建 G/F 模块信号。

用途
----
1. 分岔前几何引导（G）：对指定分岔的首次接近窗口，逐步计算
   - 每竞争出口的相对法向投影 x = (p_w - pJ)·n / R
   - 窗口位移投影 Δp_w·n / R
   - 尖端方向与目标/竞争出口切向的点积差
   - 目标深度 / 竞争深度及其变化
2. 运动反馈（F）：对指定步窗口计算每器械的
   - 实际正向材料进给、参考弧长净增量、尖端净位移、折线长度、最大偏移、
     导丝导管相对位移，及效率 η = Δs / Σ max(Δxtip, 0)

口径与控制器实现完全一致（bsf_controller.py 的 _g_features / _f_window），
但只用归档字段：弯头方向（axis/bend）未归档，对应特征标记 unavailable，
由短物理段补齐（protocol.md §离线限制）。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_NEW = _HERE.parent
_ENDO = _HERE.parents[2]
_CAND = _ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
_MP = _ENDO / "diagnostics/multi_path_long_range_validation_v1"
for _p in (_CAND, _MP):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import BranchSet  # noqa: E402
from branch_entry import build_junction_geoms  # noqa: E402


def _unit(v):
    a = np.asarray(v, float)
    n = float(np.linalg.norm(a))
    if n < 1e-12 or not np.isfinite(n):
        return None
    return a / n


def load_task(task_path: Path) -> dict:
    return json.loads(task_path.read_text(encoding="utf-8"))


def junction_of(task: dict, name: str) -> dict:
    for j in task["junctions"]:
        if j["name"] == name:
            return j
    raise KeyError(f"junction {name} not in task")


def build_geoms(task: dict, name: str):
    junc = junction_of(task, name)
    branch_names = list(task["branch_set"])
    branches = BranchSet(branch_names)
    b_lines = {n: np.asarray(ln.points, float) for n, ln in branches.lines.items()}
    b_radii = {n: np.asarray(ln.radii, float) for n, ln in branches.lines.items()}
    key = junc["outgoing_branch"].replace("brain_branch_", "b")
    comps = [c.replace("brain_branch_", "b") for c in junc.get("competitors") or []]
    jj = {"name": name, "arc": float(junc["arc_on_reference_mm"]),
          "point_mm": junc["point_mm"], "target": key, "competitors": comps}
    grp = build_junction_geoms(jj, b_lines, b_radii)
    return jj, grp, branches


def mother_tangent(ref_tangents, ref_s, arc: float, back: float = 2.5,
                   fwd: float = 0.3):
    """参考路径在分岔前 [arc-back, arc-fwd] 区间的平均切向（母支局部切向）。"""
    sel = [t for s, t in zip(ref_s, ref_tangents)
           if arc - back <= float(s) <= arc - fwd]
    if not sel:
        return None
    u = np.mean(np.asarray(sel, float), axis=0)
    return _unit(u)


def exit_tangent(geom, length_mm: float = 1.5):
    """出口切向：自分岔点起 length_mm 弧长区间的平均切向（过滤重叠段/退化方向）。"""
    m = geom.s <= length_mm
    if int(m.sum()) < 2:
        return _unit(geom.T[0])
    u = np.mean(geom.T[m], axis=0)
    return _unit(u)


def g_features(jj, grp, p_w, tan_w, ref_tangents, ref_s, t_mother=None):
    """与 bsf_controller._g_features 同口径的逐步特征。"""
    pJ = np.asarray(jj["point_mm"], float)
    p = np.asarray(p_w, float).reshape(3)
    u = _unit(np.asarray(tan_w, float)) if tan_w is not None else None
    t = t_mother if t_mother is not None else mother_tangent(
        ref_tangents, ref_s, float(jj["arc"]))
    out = {"pJ": pJ.tolist(), "t_mother": None if t is None else t.tolist(),
           "tip_dir": None if u is None else u.tolist(), "competitors": {}}
    if t is None:
        return out
    I = np.eye(3)
    for cname in jj["competitors"]:
        g_t = grp[jj["target"]]
        g_c = grp[cname]
        d_t = exit_tangent(g_t)
        d_c = exit_tangent(g_c)
        if d_t is None or d_c is None:
            out["competitors"][cname] = {"error": "degenerate_exit_tangent"}
            continue
        n = _unit((I - np.outer(t, t)) @ (d_t - d_c))
        R = float(g_t.R[0]) if (g_t.R is not None and g_t.R[0] > 0) else None
        e = {"d_target": d_t.tolist(), "d_comp": d_c.tolist(),
             "n": None if n is None else n.tolist(), "R_mm": R}
        if n is not None and R is not None and np.isfinite(R):
            e["x"] = float(np.dot(p - pJ, n) / R)
        else:
            e["x"] = None
        if u is not None:
            e["tip_dot_target"] = float(np.dot(u, d_t))
            e["tip_dot_comp"] = float(np.dot(u, d_c))
            e["tip_dot_diff"] = float(np.dot(u, d_t - d_c))
        out["competitors"][cname] = e
    return out


def f_window(recs, i0, i1):
    """对 records[i0..i1]（闭区间）计算双器械窗口指标（与 _f_window 同口径）。"""
    out = {}
    for tag, pos_k, mat_k, arc_k in (
            ("wire", "tip_pos_mm", "material_mm", "arc_mm"),
            ("cath", "cath_tip_pos_mm", "cath_material_mm", "cath_arc_mm")):
        ps = [np.asarray(r[pos_k], float) for r in recs]
        mats = [float(r[mat_k]) for r in recs]
        arcs = [float(r[arc_k]) for r in recs]
        feed_pos = 0.0
        for a in range(i0 + 1, i1 + 1):
            feed_pos += max(mats[a] - mats[a - 1], 0.0)
        disp = float(np.linalg.norm(ps[i1] - ps[i0]))
        poly = 0.0
        exc = 0.0
        for a in range(i0 + 1, i1 + 1):
            poly += float(np.linalg.norm(ps[a] - ps[a - 1]))
            exc = max(exc, float(np.linalg.norm(ps[a] - ps[i0])))
        ds = arcs[i1] - arcs[i0]
        eta = (ds / feed_pos) if feed_pos > 1e-9 else None
        out[tag] = {"feed_pos_mm": feed_pos, "arc_net_mm": ds,
                    "tip_net_disp_mm": disp, "polyline_mm": poly,
                    "max_excursion_mm": exc, "eta": eta,
                    "xtip0": mats[i0], "xtip1": mats[i1]}
    out["wire_cath_rel_disp_mm"] = (
        (float(recs[i1]["material_mm"]) - float(recs[i1]["cath_material_mm"]))
        - (float(recs[i0]["material_mm"]) - float(recs[i0]["cath_material_mm"])))
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--task", required=True)
    ap.add_argument("--junction", required=True)
    ap.add_argument("--g-window", default="", help="s0,s1 (G 特征窗口，闭区间)")
    ap.add_argument("--f-window", default="", help="step0,step1 (F 窗口，闭区间)")
    ap.add_argument("--out", default="")
    args = ap.parse_args()
    run = Path(args.run_dir)
    task = load_task(Path(args.task))
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in nav["records"] if r.get("step") is not None
            and int(r["step"]) >= 0]
    by_step = {int(r["step"]): r for r in recs}
    jj, grp, branches = build_geoms(task, args.junction)
    ref = task["reference_path"]
    pts = np.asarray(Path(ref["file"]).read_bytes()) if False else None
    # 参考路径直接读 smoothed npy（单位 m → mm）
    ref_pts = np.load(Path(_ENDO) / ref["file"]) * 1000.0
    ref_s = np.concatenate([[0.0], np.cumsum(
        np.linalg.norm(np.diff(ref_pts, axis=0), axis=1))])
    ref_tan = np.diff(ref_pts, axis=0)
    ref_tan /= np.maximum(np.linalg.norm(ref_tan, axis=1)[:, None], 1e-12)
    ref_tan = np.vstack([ref_tan, ref_tan[-1]])
    t_m = mother_tangent(ref_tan, ref_s, float(jj["arc"]))
    out = {"junction": args.junction, "task_id": task["task_id"],
           "run_dir": str(run), "t_mother": None if t_m is None else t_m.tolist(),
           "g_rows": [], "f_window": None}
    if args.g_window:
        s0, s1 = (float(x) for x in args.g_window.split(","))
        for stp in sorted(by_step):
            if s0 <= stp <= s1:
                r = by_step[stp]
                f = g_features(jj, grp, r["tip_pos_mm"], r.get("tip_tangent"),
                               ref_tan, ref_s, t_mother=t_m)
                ctl = r.get("controller") or {}
                v4 = ctl.get("v4") or {}
                f["step"] = stp
                f["s_w"] = float(r["arc_mm"])
                f["material_mm"] = float(r["material_mm"])
                f["nearest"] = (r.get("branch") or {}).get("nearest")
                f["depth_target"] = v4.get("depth")
                f["sib_depth"] = v4.get("sib_depth")
                f["mode"] = r.get("mode")
                out["g_rows"].append(f)
    if args.f_window:
        a, b = (int(x) for x in args.f_window.split(","))
        ia = next(i for i, r in enumerate(recs) if int(r["step"]) == a)
        ib = next(i for i, r in enumerate(recs) if int(r["step"]) == b)
        out["f_window"] = {"steps": [a, b], **f_window(recs, ia, ib)}
    if args.out:
        Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1),
                                  encoding="utf-8")
    print(json.dumps(out, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
