#!/usr/bin/env python
"""D2/D3 图表：消融对比、分叉几何、恢复时间线。"""
from __future__ import annotations

import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, HERE)
sys.path.insert(0, OLD)
import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

FIG = os.path.join(HERE, "figures")
os.makedirs(FIG, exist_ok=True)
TRAJ = os.path.join(HERE, "trajectories")


def read_rows():
    p = os.path.join(HERE, "controller_ablation.csv")
    if not os.path.exists(p):
        return []
    import csv
    return list(csv.DictReader(open(p, encoding="utf-8")))


def fig_ablation():
    rows = read_rows()
    if not rows:
        return
    ctrls = [c for c in ("C0", "C1", "C2", "C3")
             if any(r["controller"] == c for r in rows)]
    metrics = [("branch50_max_depth_mm", "branch_50 max depth (mm)"),
               ("overfeed_mm", "overfeed ins_w - s (mm)"),
               ("lcp_warnings", "LCP warnings"),
               ("branch51_max_depth_mm", "branch_51 max depth (mm)")]
    fig, axes = plt.subplots(2, 2, figsize=(10, 7))
    for ax, (key, label) in zip(axes.ravel(), metrics):
        data = [[float(r[key]) for r in rows if r["controller"] == c] for c in ctrls]
        ax.boxplot(data, labels=ctrls)
        ax.scatter([i + 1 for i, d in enumerate(data) for _ in d],
                   [v for d in data for v in d], s=14, color="C0", zorder=3)
        ax.set_ylabel(label)
        ax.grid(alpha=0.2)
    fig.suptitle("D2/D3 controller ablation (3 initial phases; D3 has 2 roll variants)")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "ablation_metrics.png"), dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 4))
    for i, c in enumerate(ctrls):
        data = [float(r["max_s_mm"]) for r in rows if r["controller"] == c]
        ax.scatter([i + 1] * len(data), data, s=30)
    ax.set_xticks(range(1, len(ctrls) + 1))
    ax.set_xticklabels(ctrls)
    ax.axhline(93.4, color="C3", ls=":", label="49->51 junction")
    ax.set_ylabel("max reference path s (mm)")
    ax.legend()
    ax.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "ablation_max_s.png"), dpi=150)
    plt.close(fig)


def fig_geometry():
    B = EC.load_branches()
    c49, c50, c51 = B["brain_branch_49"].c, B["brain_branch_50"].c, B["brain_branch_51"].c
    j = c49[-1]
    out50 = (c50[4] - c50[0]); out50 /= np.linalg.norm(out50)
    out51 = (c51[4] - c51[0]); out51 /= np.linalg.norm(out51)
    in49 = (c49[-1] - c49[-6]); in49 /= np.linalg.norm(in49)
    fig = plt.figure(figsize=(8, 7))
    ax = fig.add_subplot(111, projection="3d")
    for c, color, name in [(c49, "C4", "49"), (c50, "C3", "50"), (c51, "C5", "51")]:
        ax.plot(c[:, 0], c[:, 1], c[:, 2], color=color, lw=2, label=f"br_{name}")
    scale = 4.0
    for v, color, name in [(in49, "C4", "in49"), (out50, "C3", "out50"),
                           (out51, "C5", "out51")]:
        ax.quiver(*j, *(v * scale), color=color, arrow_length_ratio=0.2)
        ax.text(*(j + v * scale), name, fontsize=8, color=color)
    ax.set_xlim(90, 100); ax.set_ylim(95, 112); ax.set_zlim(34, 42)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.legend(fontsize=7)
    ax.set_title("49 / 50 / 51 junction geometry (vessel CS, mm)")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "geometry_junction51.png"), dpi=150)
    plt.close(fig)


def fig_traj3d():
    B = EC.load_branches()
    fig = plt.figure(figsize=(8, 7))
    ax = fig.add_subplot(111, projection="3d")
    for nm, color in [("brain_branch_49", "C4"), ("brain_branch_50", "C3"),
                      ("brain_branch_51", "C5")]:
        c = B[nm].c
        ax.plot(c[:, 0], c[:, 1], c[:, 2], color=color, lw=2.5,
                label=nm.replace("brain_branch_", "br_"))
    for cid, color, ls in [("d2_c0_a", "C0", "-"),
                           ("d2_c1_a", "C2", "--"),
                           ("d3_a_p90", "C1", "-.")]:
        p = os.path.join(TRAJ, f"{cid}.json")
        if not os.path.exists(p):
            continue
        d = json.load(open(p, encoding="utf-8"))
        tip = np.asarray([r["tip"] for r in d["records"]], dtype=float)
        ax.plot(tip[:, 0], tip[:, 1], tip[:, 2], color=color, ls=ls, lw=1.5,
                label=cid)
    ax.set_xlim(90, 100); ax.set_ylim(95, 112); ax.set_zlim(34, 42)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.legend(fontsize=7)
    ax.set_title("49/50/51 junction: C0 vs C1 vs C3 tip trajectories")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "junction51_trajectories_3d.png"), dpi=150)
    plt.close(fig)


def fig_recovery():
    fs = sorted(glob.glob(os.path.join(TRAJ, "d3_*.json")))
    if not fs:
        return
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    for f in fs:
        d = json.load(open(f, encoding="utf-8"))
        cid = d["case_id"]
        s = [r["path_s"] for r in d["records"]]
        st = [r["step"] for r in d["records"]]
        axes[0].plot(st, s, lw=1.2, label=cid)
        rec = [r["step"] for r in d["records"]
               if str(r["policy_tag"].get("policy_stage", "")).startswith("recovery")]
        for t in rec:
            axes[0].axvline(t, color="0.7", lw=0.4)
        cp = [r["contacts_point"] for r in d["records"]]
        axes[1].plot(st, cp, lw=1.0, label=cid)
    axes[0].axhline(93.4, color="C3", ls=":", lw=0.8)
    axes[0].set_ylabel("reference path s (mm)")
    axes[1].set_ylabel("Triangle-Point contacts")
    axes[1].set_xlabel("env step")
    axes[0].legend(fontsize=6)
    axes[0].set_title("D3 recovery runs (grey vertical lines: recovery commands)")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "d3_recovery.png"), dpi=150)
    plt.close(fig)


def main():
    fig_ablation()
    fig_geometry()
    fig_traj3d()
    fig_recovery()
    print("figures ->", FIG)


if __name__ == "__main__":
    main()
