"""运动传递指标（机制分析核心）：把 run 记录统一成可比较的逐环境步表与窗口指标。

定义（与任务 §4.2 一致，全部显式给出单位）：
  s_w      导丝尖端沿参考路径的弧长进度（mm），来自 PathTracker 连续投影
  x_w,x_c  导丝/导管的**材料进给量**（mm，插入长度），基端控制量
  l_e      x_w - x_c（材料露出量, mm）
  l_T,l_C  导丝尖端在目标支/竞争支内的局部深度（mm，自分叉端点起的沿支弧长）
  d_T,d_C  尖端到目标支/竞争支中心线的最近距离（mm）
  m_b      min(d_C) - d_T（目标支距离优势, mm）
  u_tip    最近 3 个环境步的真实尖端位移方向（单位向量）
  c_theta  cos(angle(u_tip, 目标支行进方向))
  eta_s    ds_w / dx_w（轴向推进传递效率）
  eta_T    dl_T / dx_w（目标支深度传递效率）
窗口规则：只在 dx_w >= MIN_FEED 的窗口计算 eta（避免近零分母）；dx_w <= 0 时记 None。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
for _p in (ROOT, ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env",
           ROOT / "diagnostics/multi_path_long_range_validation_v1", HERE / "analysis"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import _arc_lengths  # noqa: E402
from entry_eval import junction_geoms, key_of  # noqa: E402

MIN_FEED = 0.10


def branch_dir(branches: Dict[str, np.ndarray], name: str, junction: np.ndarray,
               chord: float = 3.0) -> np.ndarray:
    """从分叉点向外的支行进方向（弦长 chord 的平滑，避免端点噪声）。"""
    P = np.asarray(branches[name], float)
    d0 = float(np.linalg.norm(P[0] - junction))
    d1 = float(np.linalg.norm(P[-1] - junction))
    seq = P if d0 <= d1 else P[::-1]
    s = _arc_lengths(seq)
    k = int(np.clip(np.searchsorted(s, chord), 1, len(seq) - 1))
    v = seq[k] - seq[0]
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.zeros(3)


def step_table(run_dir: Path, task: dict, geoms: Dict[str, dict]) -> List[dict]:
    d = json.loads((run_dir / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in d["records"] if int(r["step"]) >= 0]
    names = [j["name"] for j in task["junctions"]]
    arcs = {j["name"]: float(j["arc_on_reference_mm"]) for j in task["junctions"]}
    rows = []
    for r in recs:
        s_w = float(r["arc_mm"])
        jn = min(names, key=lambda n: abs(arcs[n] - s_w))
        g = geoms[jn]
        tgt = g["spec"]["target"]
        comps = g["spec"]["competitors"]
        p = np.asarray(r["tip_pos_mm"], float)
        t = g["grp"][tgt].project(p) if tgt in g["grp"] else None
        crow = {c: g["grp"][c].project(p) for c in comps if c in g["grp"]}
        u = None
        if len(rows) >= 2:
            dv = p - np.asarray(rows[-2]["tip_pos"], float)
            n = float(np.linalg.norm(dv))
            if n > 1e-6:
                u = dv / n
        dT = None if t is None else float(t["d_mm"])
        dC = None
        if crow:
            dC = min(float(v["d_mm"]) for v in crow.values())
        ax = None if t is None else np.asarray(t["tangent"], float)
        cth = None
        if u is not None and ax is not None and float(np.linalg.norm(ax)) > 1e-9:
            cth = float(np.dot(u, ax / np.linalg.norm(ax)))
        ctrl = r.get("controller") or {}
        j2 = ctrl.get("j2") or {}
        rows.append({
            "step": int(r["step"]), "mode": r.get("mode"),
            "s_w": s_w, "x_w": float(r["material_mm"]),
            "x_c": float(r["cath_material_mm"]),
            "expo": float(r["exposure_material_mm"]),
            "s_c": float(r["cath_arc_mm"]),
            "junc": jn, "target": tgt,
            "l_T": None if t is None else float(t["depth_mm"]),
            "d_T": dT, "d_C": dC,
            "m_b": None if (dT is None or dC is None) else float(dC - dT),
            "R_T": None if t is None else float(t["radius_mm"]),
            "in_T": None if t is None else bool(t["inside_corridor"]),
            "l_C": ({c: float(v["depth_mm"]) for c, v in crow.items()} or None),
            "c_theta": cth,
            "safety_ok": bool((r.get("safety") or {}).get("ok") is True),
            "min_gap": (r.get("safety") or {}).get("min_surface_gap"),
            "v_w": (ctrl.get("v_cmd_wire")), "w_w": (ctrl.get("omega_cmd_wire")),
            "v_c": (ctrl.get("v_cmd_cath")),
            "j2_phase": j2.get("phase"), "j2_trial": j2.get("trial"),
            "tip_pos": p.tolist(),
            "free_turn_deg": (r.get("free_segment") or {}).get("free_turn_total_deg"),
            "free_arc_mm": (r.get("free_segment") or {}).get("free_arc_mm"),
        })
    return rows


def window(rows: List[dict], i0: int, i1: int) -> dict:
    """[i0, i1] 闭区间的传递指标。"""
    a, b = rows[i0], rows[i1]
    dxw = b["x_w"] - a["x_w"]
    dxc = b["x_c"] - a["x_c"]
    ds = b["s_w"] - a["s_w"]
    dlT = (None if (b["l_T"] is None or a["l_T"] is None)
           else b["l_T"] - a["l_T"])
    out = {"i0": i0, "i1": i1, "step0": a["step"], "step1": b["step"],
           "n_steps": b["step"] - a["step"] + 1,
           "dx_w": dxw, "dx_c": dxc, "d_expo": b["expo"] - a["expo"],
           "ds_w": ds, "dl_T": dlT,
           "d_d_T": (None if (a["d_T"] is None or b["d_T"] is None)
                     else b["d_T"] - a["d_T"]),
           "eta_s": (ds / dxw) if dxw >= MIN_FEED else None,
           "eta_T": (dlT / dxw) if (dxw >= MIN_FEED and dlT is not None) else None,
           "c_theta_end": b["c_theta"],
           "expo0": a["expo"], "expo1": b["expo"],
           "n_safety_fail": int(sum(1 for r in rows[i0:i1 + 1] if not r["safety_ok"])),
           "modes": sorted({r["mode"] for r in rows[i0:i1 + 1]})}
    return out


def jam_scan(rows: List[dict], win: int = 4, feed_mm: float = 0.22,
             gain_mm: float = 0.10) -> List[dict]:
    """复现历史受阻定义（4 步窗口：材料 >= 0.22 mm 且弧长 <= 0.10 mm）。"""
    out = []
    for i in range(win, len(rows)):
        a, b = rows[i - win], rows[i]
        dxw = b["x_w"] - a["x_w"]
        ds = b["s_w"] - a["s_w"]
        dlT = (None if (a["l_T"] is None or b["l_T"] is None)
               else b["l_T"] - a["l_T"])
        if dxw >= feed_mm and ds <= gain_mm:
            out.append({"step": b["step"], "dx_w": dxw, "ds_w": ds, "dl_T": dlT,
                        "expo": b["expo"], "l_T": b["l_T"],
                        "junc": b["junc"], "mode": b["mode"],
                        "c_theta": b["c_theta"]})
    return out


def print_window(rows: List[dict], lo: int, hi: int, every: int = 1) -> None:
    print(f"{'step':>4s} {'mode':<24s} {'s_w':>8s} {'x_w':>7s} {'x_c':>7s} "
          f"{'expo':>6s} {'l_T':>6s} {'d_T':>5s} {'d_C':>5s} {'c_th':>6s} "
          f"{'v_w':>5s} {'w_w':>5s} {'v_c':>5s} {'gap':>7s}")
    for r in rows:
        if r["step"] < lo or r["step"] > hi:
            continue
        if (r["step"] - lo) % every:
            continue
        print(f"{r['step']:4d} {str(r['mode'])[:24]:<24s} {r['s_w']:8.3f} "
              f"{r['x_w']:7.3f} {r['x_c']:7.3f} {r['expo']:6.2f} "
              f"{'-' if r['l_T'] is None else format(r['l_T'], '.2f'):>6s} "
              f"{'-' if r['d_T'] is None else format(r['d_T'], '.3f'):>5s} "
              f"{'-' if r['d_C'] is None else format(r['d_C'], '.3f'):>5s} "
              f"{'-' if r['c_theta'] is None else format(r['c_theta'], '+.3f'):>6s} "
              f"{'-' if r['v_w'] is None else format(r['v_w'], '.2f'):>5s} "
              f"{'-' if r['w_w'] is None else format(r['w_w'], '.2f'):>5s} "
              f"{'-' if r['v_c'] is None else format(r['v_c'], '.2f'):>5s} "
              f"{'-' if r['min_gap'] is None else format(r['min_gap'], '+.4f'):>7s}")


def main() -> None:
    task = json.loads((ROOT / "diagnostics/practical_long_range_navigation_v3/tasks/"
                       "task_A_branch_137.json").read_text())
    geoms = junction_geoms(task)
    run = ROOT / (sys.argv[1] if len(sys.argv) > 1 else
                  "diagnostics/practical_long_range_navigation_v3/runs/D2_goal")
    rows = step_table(run, task, geoms)
    print(f"run={run.name} steps={len(rows)}")
    jam = jam_scan(rows)
    print(f"jam-like 4-step windows: {len(jam)}")
    for e in jam[:6]:
        print("  ", e)
    lo = int(sys.argv[2]) if len(sys.argv) > 2 else 170
    hi = int(sys.argv[3]) if len(sys.argv) > 3 else 270
    print_window(rows, lo, hi, every=int(sys.argv[4]) if len(sys.argv) > 4 else 1)


if __name__ == "__main__":
    main()
