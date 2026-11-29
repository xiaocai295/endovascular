#!/usr/bin/env python
"""D2 失败状态的连续梁曲线离线核验。

球间弦是保守近似；本脚本用激活碰撞点的三次样条（按 xPointList 排序）
以 0.01 mm 采样，对实际三角网格做有符号间隙检查，报告：
  - 球间弦最小间隙（与在线 safety 一致）
  - 样条曲线最小间隙
  - 最坏位置/弧长
只读，不运行 SOFA。
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np
from scipy.interpolate import CubicSpline

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
import tube_geometry as G  # noqa: E402

OUT = os.path.abspath(os.path.join(_HERE, "..", "results"))


def signed_mesh(mesh_path):
    import pyvista as pv
    m = pv.read(mesh_path).triangulate()
    m.compute_normals(cell_normals=True, point_normals=False, inplace=True,
                      consistent_normals=True, auto_orient_normals=False,
                      split_vertices=False)
    normals = np.asarray(m.cell_data["Normals"], dtype=float)

    def f(points):
        p = np.asarray(points, dtype=float).reshape(-1, 3)
        cid, closest = m.find_closest_cell(p, return_closest_point=True)
        cid = np.asarray(cid, dtype=int).reshape(-1)
        closest = np.asarray(closest, dtype=float).reshape(-1, 3)
        d = np.linalg.norm(p - closest, axis=1)
        side = np.einsum("ij,ij->i", p - closest, normals[cid])
        return np.where(side > 0, d, -d)

    return f


def active_points(z, length, frame=-1):
    coll = np.asarray(z["coll"][frame], dtype=float)
    xpl = np.asarray(z["xpl"][frame], dtype=float)
    xtip = float(np.asarray(z["xtips"][frame]).reshape(-1)[0])
    global_s = xpl + xtip - length
    order = np.argsort(xpl)
    xpl_s = xpl[order]
    coll_s = coll[order]
    keep = global_s[order] > 0.05
    # 排除重合点（同一 xpl 的重复）
    uniq = np.concatenate([[True], np.diff(xpl_s) > 1e-6])
    keep = keep & uniq
    return coll_s[keep], xpl_s[keep], xtip


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", required=True)
    ap.add_argument("--mesh", required=True)
    ap.add_argument("--length", type=float, default=60.0)
    ap.add_argument("--radius", type=float, default=0.25)
    ap.add_argument("--ds", type=float, default=0.01)
    ap.add_argument("--all-frames", action="store_true")
    ap.add_argument("--bend-radius", type=float, default=2.0)
    ap.add_argument("--line-length", type=float, default=6.0)
    args = ap.parse_args()

    z = np.load(os.path.join(OUT, f"{args.case}.npz"), allow_pickle=True)
    sdf = signed_mesh(args.mesh)
    cline, _, _ = G.make_centerline(
        [("line", args.line_length), ("arc", args.bend_radius, 90.0),
         ("line", args.line_length)], ds=2.0)
    s_total = float(np.linalg.norm(np.diff(cline, axis=0), axis=1).sum())

    def check_frame(frame, xtip):
        pts, xpl, _ = active_points(z, args.length, frame)
        if len(pts) < 6:
            return None
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        u = np.concatenate([[0.0], np.cumsum(seg)])
        uu = np.linspace(u[0], u[-1], max(int(u[-1] / args.ds), 2))
        spline = np.column_stack([
            CubicSpline(u, pts[:, k], bc_type="natural")(uu) for k in range(3)
        ])
        chord = np.column_stack([
            np.interp(uu, u, pts[:, k]) for k in range(3)
        ])
        s_s, _, _, _ = G.project_to_polyline_s(spline, cline)
        # 只用主血管轴向上的点；开放式远端之外的自由尖端不算管壁间隙。
        mask = (s_s > 0.05) & (s_s < s_total - 0.05)
        if not mask.any():
            return None
        gs = sdf(spline[mask]) - args.radius
        gc = sdf(chord[mask]) - args.radius
        ks = int(np.argmin(gs))
        kc = int(np.argmin(gc))
        idx = np.flatnonzero(mask)
        return {
            "xtip": float(xtip),
            "n_active_points": int(len(pts)),
            "max_active_spacing_mm": float(seg.max()),
            "n_samples": int(mask.sum()),
            "min_gap_spline_mm": float(gs[ks]),
            "min_gap_chord_mm": float(gc[kc]),
            "worst_spline_point": spline[idx[ks]].tolist(),
            "worst_chord_point": chord[idx[kc]].tolist(),
            "n_spline_below_tol": int(np.sum(gs < -0.02)),
            "n_chord_below_tol": int(np.sum(gc < -0.02)),
        }

    if args.all_frames:
        frames = []
        for i in range(len(z["xtips"])):
            xt = float(np.asarray(z["xtips"][i]).reshape(-1)[0])
            r = check_frame(i, xt)
            if r is not None:
                r["frame"] = i
                frames.append(r)
        worst_s = min(frames, key=lambda r: r["min_gap_spline_mm"])
        worst_c = min(frames, key=lambda r: r["min_gap_chord_mm"])
        out = {
            "case": args.case, "mesh": args.mesh, "all_frames": True,
            "n_frames": len(frames),
            "worst_spline": worst_s, "worst_chord": worst_c,
            "frames": frames,
        }
    else:
        xtip = float(np.asarray(z["xtips"][-1]).reshape(-1)[0])
        out = {"case": args.case, "mesh": args.mesh, "all_frames": False}
        out.update(check_frame(-1, xtip))
    path = os.path.join(OUT, f"{args.case}_spline_check.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    print(json.dumps(out if not args.all_frames else {
        "case": out["case"], "n_frames": out["n_frames"],
        "worst_spline": out["worst_spline"], "worst_chord": out["worst_chord"]},
        indent=1))


if __name__ == "__main__":
    main()
