#!/usr/bin/env python
"""生成 v3 诊断图：D2 连续间隙与弯道放大、R3 导引通道自然形状对照。"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

os.environ.setdefault("MPLCONFIGDIR", "/tmp/endovascular-matplotlib")
_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
import tube_geometry as G  # noqa: E402

OUT = os.path.abspath(os.path.join(_HERE, "..", "results"))

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def read_obj_edges(path):
    vs, fs = [], []
    with open(path, encoding="utf-8") as f:
        for line in f:
            if line.startswith("v "):
                vs.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                fs.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    vs = np.asarray(vs)
    fs = np.asarray(fs)
    e = set()
    for tri in fs:
        for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
            e.add((min(a, b), max(a, b)))
    return vs, np.asarray(sorted(e))


def fig_d2():
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    ax = axes[0]
    for case, color, label in (
        ("d2_continuous_10epmm", "C3", "dt=0.003 (original)"),
        ("d2_continuous_10epmm_dt00015", "C0", "dt=0.0015 (single control)"),
    ):
        d = json.load(open(os.path.join(OUT, f"{case}_spline_check.json")))
        fr = d["frames"]
        x = [f["xtip"] for f in fr]
        y = [f["min_gap_spline_mm"] for f in fr]
        ax.plot(x, y, "-o", ms=3, color=color, label=label)
        w = d["worst_spline"]
        ax.plot([w["xtip"]], [w["min_gap_spline_mm"]], "x", color=color, ms=8)
    ax.axhline(-0.02, color="k", ls="--", lw=1, label="-0.02 mm tolerance")
    ax.axhline(0.0, color="0.7", lw=0.8)
    ax.set_xlabel("xtip (mm)")
    ax.set_ylabel("min solid gap (mm)")
    ax.set_title("D2 continuous-beam spline sampling vs actual mesh")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7)

    # 弯道放大：dt=0.003 失败帧
    z = np.load(os.path.join(OUT, "d2_continuous_10epmm.npz"), allow_pickle=True)
    coll = np.asarray(z["coll"][-1], dtype=float)
    xpl = np.asarray(z["xpl"][-1], dtype=float)
    xt = float(np.asarray(z["xtips"][-1])[0])
    keep = (xpl + xt - 60.0) > 0.05
    pts = coll[keep]
    vs, edges = read_obj_edges(os.path.join(OUT, "tube_d2_continuous_10epmm.obj"))
    ax = axes[1]
    for a, b in edges:
        ax.plot(vs[[a, b], 0], vs[[a, b], 1], color="0.8", lw=0.3)
    ax.plot(pts[:, 0], pts[:, 1], "-o", ms=1.2, color="C3",
            label="active sphere centers")
    d = json.load(open(os.path.join(OUT, "d2_continuous_10epmm_spline_check.json")))
    w = np.asarray(d["worst_spline"]["worst_spline_point"])
    ax.plot([w[0]], [w[1]], "k*", ms=10,
            label=f"worst {d['worst_spline']['min_gap_spline_mm']:.4f} mm")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlim(4.5, 9.5)
    ax.set_ylim(-1.2, 2.8)
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_title("D2 bend: 16-gon mesh + 10 edges/mm collision points")
    ax.legend(fontsize=7)
    ax.grid(alpha=0.2)
    fig.tight_layout()
    path = os.path.join(OUT, "fig_d2_continuous.png")
    fig.savefig(path, dpi=170)
    print("saved", path)


def fig_r3():
    fig, ax = plt.subplots(figsize=(6.4, 5.2))
    # guide + vessel outline
    cl, tan, _ = G.make_centerline([("line", 24.0)], ds=0.2)
    for sgn in (1, -1):
        ax.plot(cl[:, 0], sgn * 0.8 * np.ones(len(cl)), color="0.65", lw=1,
                ls="--")
    gcl, gtan, _ = G.make_centerline([("line", 6.0)], ds=0.2)
    gx = gcl[:, 0] - 4.0
    for sgn in (1, -1):
        ax.plot(gx, sgn * 0.5 * np.ones(len(gx)), color="C2", lw=1.2)
    ax.axvline(0.0, color="0.4", lw=0.8)
    ax.axvline(2.0, color="C2", lw=0.8, ls=":")

    for case, color, label in (
        ("r3_entrance_jtip_guide", "C3", "J-tip"),
        ("r3_entrance_straight_guide", "C0", "no-precurve"),
    ):
        d = json.load(open(os.path.join(OUT, f"{case}.json")))
        tips = np.array([r["tip"] for r in d["records"]])
        ax.plot(tips[:, 0], tips[:, 1], "-o", ms=3, color=color, label=label)
        ax.plot(tips[-1, 0], tips[-1, 1], "s", color=color, ms=7)
        ax.annotate(
            f"{label}: gap={d['records'][-1]['min_surface_gap']:.4f} mm",
            xy=(tips[-1, 0], tips[-1, 1]),
            xytext=(tips[-1, 0] + 0.3, tips[-1, 1] + 0.35),
            fontsize=7, color=color)
    ax.set_xlim(-4.5, 7.0)
    ax.set_ylim(-1.4, 1.4)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_title("R3 guide channel: J-tip vs no-precurve (same 30 x 0.2 mm feed)")
    ax.grid(alpha=0.25)
    ax.legend(fontsize=8)
    fig.tight_layout()
    path = os.path.join(OUT, "fig_r3_guide_comparison.png")
    fig.savefig(path, dpi=170)
    print("saved", path)


if __name__ == "__main__":
    fig_d2()
    fig_r3()
