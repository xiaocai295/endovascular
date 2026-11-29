#!/usr/bin/env python
"""D0：离线审计（不启动仿真）。

输出：
    branch_entry_audit.csv   所有已有轨迹的统一分支事件
    branch_entry_summary.csv 每个 case 的摘要
    lcp_timeline.csv         LCP 警告与关键事件的时间线（有 marker 的精确到 step）
    geometry_495051.json     49/50/51 分叉几何
    D0_data.json             供报告引用的结构化数据
"""
from __future__ import annotations

import csv
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import entry_criteria as EC  # noqa: E402
import diag_lib as L  # noqa: E402

ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
OLDTRAJ = os.path.join(OLD, "trajectories")
REPS = ["g2_j3_m135", "g2_j3_p000", "g2_full_d"]


def _unit(v):
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else v


def geometry(branches, path, path_xyz):
    B = branches
    c49, c50, c51 = B["brain_branch_49"].c, B["brain_branch_50"].c, B["brain_branch_51"].c
    j = c49[-1]
    # 端点连接
    conn = {
        "49_last": j.tolist(),
        "50_first": c50[0].tolist(),
        "51_first": c51[0].tolist(),
        "49_50_dist_mm": float(np.linalg.norm(j - c50[0])),
        "49_51_dist_mm": float(np.linalg.norm(j - c51[0])),
        "50_51_dist_mm": float(np.linalg.norm(c50[0] - c51[0])),
    }
    in49 = _unit(c49[-1] - c49[-6])
    out50 = _unit(c50[min(4, len(c50) - 1)] - c50[0])
    out51 = _unit(c51[min(4, len(c51) - 1)] - c51[0])

    def ang(a, b):
        return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))

    # 参考路径在 93.4 前后的切向
    s_j = 93.40
    i0 = int(np.argmin(np.abs(path.s - s_j)))
    t_in = path.tangents[max(i0 - 1, 0)]
    t_out = path.tangents[min(i0 + 1, len(path.s) - 1)]
    # 当前控制器的 10 mm 前视切向组合（不含 lateral 项）
    i_fut = int(np.searchsorted(path.s, path.s[i0] + 10.0, side="left"))
    i_fut = min(max(i_fut, i0 + 1), len(path.s) - 1)
    desired_c0 = _unit(0.65 * path.tangents[i_fut] + 0.35 * path.tangents[i0])

    # 中心线点到碰撞网格的有符号距离（近似局部管腔半径）
    def lumen_profile(branch, name):
        out = []
        for arc in (0.0, 1.0, 2.0, 3.0, 4.0, 5.0):
            k = int(np.searchsorted(branch.s, arc, side="left"))
            k = min(max(k, 0), len(branch.c) - 1)
            p = branch.c[k]
            signed = float(L.signed_clearance(p[None, :], L.COLLISION_OBJ)[0])
            out.append({"arc_mm": float(branch.s[k]), "point": p.tolist(),
                        "signed_mm": signed, "centerline_r_mm": float(branch.r[k])})
        return out

    # J-tip 几何
    R, angle = 2.0, math.radians(72.0)
    j_geom = {
        "bend_radius_mm": R, "bend_angle_deg": 72.0,
        "lateral_reach_mm": float(R * (1.0 - math.cos(angle))),
        "axial_extent_mm": float(R * math.sin(angle)),
        "chord_mm": float(2 * R * math.sin(angle / 2)),
    }

    # 路径切向跳变
    i51 = int(np.argmin(np.abs(path.s - 94.30)))
    g = {
        "connectivity": conn,
        "in49": in49.tolist(), "out50": out50.tolist(), "out51": out51.tolist(),
        "turn_49_to_50_deg": ang(in49, out50),
        "turn_49_to_51_deg": ang(in49, out51),
        "turn_50_to_51_deg": ang(out50, out51),
        "path_tangent_before": t_in.tolist(),
        "path_tangent_after": t_out.tolist(),
        "path_tangent_jump_deg": ang(t_in, t_out),
        "c0_desired_10mm": desired_c0.tolist(),
        "c0_desired_to_out50_deg": ang(desired_c0, out50),
        "c0_desired_to_out51_deg": ang(desired_c0, out51),
        "path_tangent_at_94.3": path.tangents[i51].tolist(),
        "lumen_50": lumen_profile(B["brain_branch_50"], "50"),
        "lumen_51": lumen_profile(B["brain_branch_51"], "51"),
        "j_tip": j_geom,
        "centerline_radii": {
            "49_end": float(B["brain_branch_49"].r[-1]),
            "50_start": float(B["brain_branch_50"].r[0]),
            "51_start": float(B["brain_branch_51"].r[0]),
        },
        "branch_lengths": {
            "49": B["brain_branch_49"].length,
            "50": B["brain_branch_50"].length,
            "51": B["brain_branch_51"].length,
        },
    }
    return g


def load_lcp():
    p = os.path.join(OLD, "lcp_by_step.json")
    if not os.path.exists(p):
        return {}, {}
    d = json.load(open(p, encoding="utf-8"))
    return d.get("per_run", {}), d.get("total_by_case", {})


def main():
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    branches = EC.load_branches()
    bindex = EC.BranchIndex(branches, path)

    case_files = (sorted(glob.glob(os.path.join(OLDTRAJ, "*.json")))
                  + sorted(glob.glob(os.path.join(HERE, "trajectories", "*.json"))))
    all_events = []
    summaries = []
    timelines = {}
    for f in case_files:
        cid = os.path.basename(f)[:-5]
        try:
            events, summary, timeline = EC.classify_case(f, path, bindex)
        except Exception as exc:  # noqa: BLE001
            print(f"[skip] {cid}: {exc}")
            continue
        all_events.extend(events)
        summaries.append(summary)
        timelines[cid] = timeline
        tags = [e.event for e in events if e.branch in
                ("brain_branch_156", "brain_branch_48", "brain_branch_49",
                 "brain_branch_50", "brain_branch_51")]
        print(f"{cid:24s} steps={summary['steps']:3d} "
              f"50_depth={summary['max_50_depth']:5.2f} 51_depth={summary['max_51_depth']:5.2f} "
              f"events={tags}")

    # branch_entry_audit.csv
    fields = list(EC.Event.__dataclass_fields__.keys())
    with open(os.path.join(HERE, "branch_entry_audit.csv"), "w", newline="",
              encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        for e in all_events:
            w.writerow({k: getattr(e, k) for k in fields})

    # branch_entry_summary.csv
    sfields = ["case_id", "steps", "first_unconfirmed_t", "first_50_t",
               "max_50_depth", "first_51_t", "max_51_depth",
               "max_51_forward_depth", "max_49_depth", "sustained_51",
               "sustained_50", "retract_50", "min_signed"]
    with open(os.path.join(HERE, "branch_entry_summary.csv"), "w", newline="",
              encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=sfields)
        w.writeheader()
        for s in summaries:
            w.writerow({k: s.get(k) for k in sfields})

    # LCP timeline
    per_run, total_by_case = load_lcp()
    lcp_rows = []
    for s in summaries:
        cid = s["case_id"]
        if cid in per_run:
            pr = per_run[cid]
            for row in pr["per_step"]:
                lcp_rows.append({
                    "case_id": cid, "t": row["step"], "kind": "step",
                    "event": "", "lcp_warnings": row["n_lcp"],
                    "lcp_errors": ";".join(f"{x:.6g}" for x in row["errors"]),
                    "s_mm": row.get("s", ""), "actual": row.get("actual", ""),
                    "lcp_step_available": True,
                    "note": "per-step marker run",
                })
            for e in all_events:
                if e.case_id != cid:
                    continue
                lcp_rows.append({
                    "case_id": cid, "t": e.t_start, "kind": "event",
                    "event": e.event, "lcp_warnings": "",
                    "lcp_errors": "", "s_mm": "", "actual": e.branch,
                    "lcp_step_available": True,
                    "note": f"branch={e.branch} n={e.n_steps} arc_gain={e.arc_gain_mm:.2f}",
                })
        else:
            lcp_rows.append({
                "case_id": cid, "t": "", "kind": "summary", "event": "",
                "lcp_warnings": total_by_case.get(cid, 0), "lcp_errors": "",
                "s_mm": "", "actual": "", "lcp_step_available": False,
                "note": "no per-step marker; only aggregate count available",
            })
            for e in all_events:
                if e.case_id != cid:
                    continue
                if e.branch not in ("brain_branch_49", "brain_branch_50", "brain_branch_51"):
                    continue
                lcp_rows.append({
                    "case_id": cid, "t": e.t_start, "kind": "event",
                    "event": e.event, "lcp_warnings": "",
                    "lcp_errors": "", "s_mm": "", "actual": e.branch,
                    "lcp_step_available": False,
                    "note": f"branch={e.branch} n={e.n_steps} arc_gain={e.arc_gain_mm:.2f}; LCP step timing unavailable",
                })
    with open(os.path.join(HERE, "lcp_timeline.csv"), "w", newline="",
              encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(lcp_rows[0].keys()))
        w.writeheader()
        w.writerows(lcp_rows)

    # geometry
    g = geometry(branches, path, path.path)
    with open(os.path.join(HERE, "geometry_495051.json"), "w", encoding="utf-8") as fh:
        json.dump(g, fh, ensure_ascii=False, indent=1)

    with open(os.path.join(HERE, "D0_data.json"), "w", encoding="utf-8") as fh:
        json.dump({"summaries": summaries,
                   "events": [e.__dict__ for e in all_events],
                   "geometry": g,
                   "timelines": timelines}, fh, ensure_ascii=False, indent=1)
    print("geometry:")
    print(json.dumps({k: v for k, v in g.items()
                      if k not in ("lumen_50", "lumen_51")}, ensure_ascii=False, indent=1))
    print("lumen_50:", json.dumps(g["lumen_50"], ensure_ascii=False))
    print("lumen_51:", json.dumps(g["lumen_51"], ensure_ascii=False))


if __name__ == "__main__":
    main()
