#!/usr/bin/env python
"""生成最终报告用的图（只读）。"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import diag_lib as L  # noqa: E402

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

TRAJ = os.path.join(HERE, "trajectories")
FIG = os.path.join(HERE, "figures")
os.makedirs(FIG, exist_ok=True)

BRANCH_COLORS = {
    "brain_branch_1": "0.6", "brain_branch_156": "C0", "brain_branch_155": "C3",
    "brain_branch_48": "C2", "brain_branch_49": "C4", "brain_branch_51": "C5",
    "brain_branch_116": "C6", "brain_branch_65": "C7", "brain_branch_37": "C8",
}


def load(cid):
    j = json.load(open(os.path.join(TRAJ, f"{cid}.json"), encoding="utf-8"))
    z = np.load(os.path.join(TRAJ, f"{cid}.npz"), allow_pickle=True)
    return j, z


def branches():
    data = json.load(open(L.BRANCH_JSON, encoding="utf-8"))["branches"]
    return {b["name"]: np.asarray(b["coordinates"], dtype=float) for b in data}


def fig_full_3d():
    B = branches()
    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(111, projection="3d")
    for name in ["brain_branch_1", "brain_branch_156", "brain_branch_48",
                 "brain_branch_49", "brain_branch_51", "brain_branch_116",
                 "brain_branch_65", "brain_branch_37"]:
        c = B[name]
        ax.plot(c[:, 0], c[:, 1], c[:, 2], color=BRANCH_COLORS.get(name, "0.5"),
                lw=2, label=name.replace("brain_branch_", "br_"))
    for cid, color, ls in [("g1_steer_s0", "C3", ":"),
                           ("g2_j2_m090", "C0", "--"),
                           ("g2_full_a", "C1", "-"),
                           ("g2_full_c", "C2", "-")]:
        p = os.path.join(TRAJ, f"{cid}.json")
        if not os.path.exists(p):
            continue
        _, z = load(cid)
        tip = np.asarray(z["tip"], dtype=float)
        ax.plot(tip[:, 0], tip[:, 1], tip[:, 2], color=color, ls=ls, lw=1.3,
                label=cid)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.legend(fontsize=6, loc="upper left")
    ax.set_title("branch_37 target sequence: wire tip trajectories (vessel CS, mm)")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g2_full_3d.png"), dpi=150)
    plt.close(fig)


def fig_junction_zoom():
    B = branches()
    fig = plt.figure(figsize=(8, 7))
    ax = fig.add_subplot(111, projection="3d")
    for name, color in [("brain_branch_1", "0.55"), ("brain_branch_156", "C0"),
                        ("brain_branch_155", "C3")]:
        c = B[name]
        ax.plot(c[:, 0], c[:, 1], c[:, 2], color=color, lw=3,
                label=name.replace("brain_branch_", "br_"))
    for cid, color in [("g1_steer_s0", "C3"), ("g1_steer_s1", "C1"),
                       ("g1_steer_s2", "C0")]:
        p = os.path.join(TRAJ, f"{cid}.json")
        if not os.path.exists(p):
            continue
        _, z = load(cid)
        tip = np.asarray(z["tip"], dtype=float)
        ax.plot(tip[:, 0], tip[:, 1], tip[:, 2], color=color, lw=2, label=cid)
        ax.scatter(tip[56:65, 0], tip[56:65, 1], tip[56:65, 2], s=8,
                   color=color)
    ax.set_xlim(74, 86)
    ax.set_ylim(103, 116)
    ax.set_zlim(30, 42)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.legend(fontsize=7)
    ax.set_title("First junction zoom: 1 / 155 / 156 and tips")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g1_junction_zoom.png"), dpi=160)
    plt.close(fig)


def fig_junction3_zoom():
    B = branches()
    fig = plt.figure(figsize=(8, 7))
    ax = fig.add_subplot(111, projection="3d")
    for name, color in [("brain_branch_49", "C4"), ("brain_branch_50", "C3"),
                        ("brain_branch_51", "C5")]:
        c = B[name]
        ax.plot(c[:, 0], c[:, 1], c[:, 2], color=color, lw=3,
                label=name.replace("brain_branch_", "br_"))
    for cid, color in [("g2_full_d", "C0"), ("g2_j3_m045", "C1"),
                       ("g2_j3_p135", "C2")]:
        p = os.path.join(TRAJ, f"{cid}.json")
        if not os.path.exists(p):
            continue
        _, z = load(cid)
        tip = np.asarray(z["tip"], dtype=float)
        ax.plot(tip[:, 0], tip[:, 1], tip[:, 2], color=color, lw=1.5, label=cid)
    ax.set_xlim(90, 100)
    ax.set_ylim(95, 103)
    ax.set_zlim(34, 42)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.legend(fontsize=7)
    ax.set_title("49 / 50 / 51 junction zoom")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g2_junction3_zoom.png"), dpi=160)
    plt.close(fig)


def fig_progress():
    fig, ax = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    for cid in ["g1_steer_s0", "g1_steer_s1", "g1_steer_s2",
                "g2_j2_m090", "g2_j2_m135", "g2_full_a", "g2_full_b",
                "g2_full_c", "g2_full_d"]:
        p = os.path.join(TRAJ, f"{cid}.json")
        if not os.path.exists(p):
            continue
        _, z = load(cid)
        s = np.asarray(z["path_s"], dtype=float)
        ax[0].plot(np.arange(len(s)), s, label=cid, lw=1.3)
        ins_w = np.asarray(z["ins"], dtype=float)[:, 0]
        ax[1].plot(np.arange(len(ins_w)), ins_w, label=cid, lw=1.3)
    ax[0].axhline(66.79, color="k", ls=":", lw=0.8)
    ax[0].axhline(79.14, color="k", ls=":", lw=0.8)
    ax[0].axhline(86.77, color="k", ls=":", lw=0.8)
    ax[0].axhline(115.44, color="k", ls=":", lw=0.8)
    ax[0].set_ylabel("reference path arc s (mm)")
    ax[1].set_ylabel("wire controller insertion xtip (mm)")
    ax[1].set_xlabel("env step")
    ax[0].legend(fontsize=6)
    ax[0].set_title("Progress and material insertion (overfeed visible as ins >> s)")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g2_progress_ins.png"), dpi=150)
    plt.close(fig)


def fig_bend_phase():
    cid = "g1_steer_s2"
    if not os.path.exists(os.path.join(TRAJ, f"{cid}.json")):
        return
    _, z = load(cid)
    rot = np.asarray(z["rot"], dtype=float)
    dof = np.asarray(z["dof"], dtype=float)
    phase, bend = [], []
    for d in dof:
        _, _, bd, ax = L.tip_frame(d)
        tp, dtp, _, _ = L.tip_frame(d)
        phase.append(L.bend_phase(dtp, ax))
        bend.append(np.degrees(bd))
    phase = np.asarray(phase)
    bend = np.asarray(bend)
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    ax[0].plot(rot[:, 0], label="rotationInstrument (wire)")
    ax[0].plot(rot[:, 1], label="rotationInstrument (catheter)")
    ax[0].set_ylabel("rad")
    ax[0].legend(fontsize=7)
    ax[1].plot(np.unwrap(phase), label="actual J-tip bend phase")
    ax[1].set_ylabel("rad (unwrapped)")
    ax[1].legend(fontsize=7)
    ax[2].plot(bend, color="C3")
    ax[2].set_ylabel("J bend angle (deg)")
    ax[2].set_xlabel("env step")
    ax[0].set_title("rotationInstrument vs actual distal J-tip direction (seed 2)")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g1_rot_vs_bendphase.png"), dpi=150)
    plt.close(fig)


def fig_phase_outcome():
    spec = json.load(open(os.path.join(HERE, "norm_phase_outcome.json"),
                          encoding="utf-8")) if os.path.exists(
        os.path.join(HERE, "norm_phase_outcome.json")) else None
    # 直接从 case_summary + case 参数生成
    rows = []
    for f in os.listdir(TRAJ):
        if not f.endswith(".json"):
            continue
        j = json.load(open(os.path.join(TRAJ, f), encoding="utf-8"))
        args = j.get("args", {})
        pol = args.get("policy")
        if pol in ("steer_phase", "phase_steer", "phase"):
            ph = float(args.get("phase_deg", 0.0))
            pre = float(args.get("pre_s_mm", 0.0))
        elif pol == "multi_stage":
            stages = json.loads(args.get("stages", "[]"))
            if not stages:
                continue
            ph = float(stages[-1]["phase_deg"])
            pre = float(stages[-1]["s"])
        else:
            continue
        _, z = load(f[:-5])
        s = np.asarray(z["path_s"], dtype=float)
        rows.append((j["case_id"], ph, pre, float(s.max())))
    if not rows:
        return
    groups = {}
    for cid, ph, pre, smax in rows:
        groups.setdefault(pre, []).append((ph, smax, cid))
    for pre, items in groups.items():
        items.sort()
        fig, ax = plt.subplots(figsize=(8, 4))
        ph = [x[0] for x in items]
        sm = [x[1] for x in items]
        ax.plot(ph, sm, "o-")
        for p, s, cid in items:
            ax.annotate(cid.replace("g1_", "").replace("g2_", ""),
                        (p, s), fontsize=6, rotation=20)
        ax.set_xlabel("applied base roll delta (deg)")
        ax.set_ylabel("max reference path arc s (mm)")
        ax.set_title(f"roll phase vs max progress (pre_s={pre:.0f} mm)")
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(FIG, f"phase_outcome_pre{pre:.0f}.png"), dpi=150)
        plt.close(fig)


def fig_entry_timeline():
    p = os.path.join(HERE, "entry_summary.json")
    if not os.path.exists(p):
        return
    d = json.load(open(p, encoding="utf-8"))
    cases = [c["case_id"] for c in d["cases"]]
    target = ["brain_branch_156", "brain_branch_48", "brain_branch_49",
              "brain_branch_51", "brain_branch_116", "brain_branch_65",
              "brain_branch_37"]
    fig, ax = plt.subplots(figsize=(11, 5))
    ylabels = []
    for i, cid in enumerate(cases):
        for j, br in enumerate(target):
            rows = [r for r in d["branch_rows"]
                    if r["case_id"] == cid and r["branch"] == br and r["entered"]]
            if not rows:
                continue
            r = rows[0]
            ax.barh(i, max(r["n_steps_inside"], 1), left=r["t_start"],
                    color=f"C{j}", alpha=0.8)
        ylabels.append(cid)
    ax.set_yticks(range(len(cases)))
    ax.set_yticklabels(ylabels, fontsize=6)
    ax.set_xlabel("env step")
    ax.set_title("Confirmed branch entries (mesh-inside + branch attribution + motion alignment)")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "entry_timeline_all.png"), dpi=150)
    plt.close(fig)


def fig_dynamics():
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    cases = [("g1_steer_s2", "successful 156 entry"),
             ("g2_full_d", "blocked at 49->51")]
    fig, axes = plt.subplots(3, len(cases), figsize=(11, 8), sharex=False)
    for col, (cid, title) in enumerate(cases):
        p = os.path.join(TRAJ, f"{cid}.json")
        if not os.path.exists(p):
            continue
        _, z = load(cid)
        tip = np.asarray(z["tip"], dtype=float)
        s = np.asarray(z["path_s"], dtype=float)
        mv = np.diff(tip, axis=0)
        spd = np.linalg.norm(mv, axis=1)
        align = []
        for t in range(1, len(tip)):
            i = int(np.argmin(np.abs(path.s - s[t])))
            tg = path.tangents[i]
            n = np.linalg.norm(mv[t - 1])
            align.append(float(np.dot(mv[t - 1] / n, tg)) if n > 1e-9 else 0.0)
        axes[0, col].plot(spd, lw=1.3)
        axes[0, col].set_ylabel("tip speed (mm/step)")
        axes[0, col].set_title(f"{cid}\n{title}", fontsize=8)
        axes[1, col].plot(align, lw=1.3, color="C2")
        axes[1, col].axhline(0, color="k", lw=0.6)
        axes[1, col].set_ylabel("move · path tangent")
        cp = np.asarray(z["contacts_point"], dtype=float)
        axes[2, col].plot(cp, lw=1.3, color="C3")
        axes[2, col].set_ylabel("Triangle-Point contacts")
        axes[2, col].set_xlabel("env step")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g2_dynamics.png"), dpi=150)
    plt.close(fig)


def fig_lcp_summary():
    p = os.path.join(HERE, "lcp_by_step.json")
    if not os.path.exists(p):
        return
    d = json.load(open(p, encoding="utf-8"))["total_by_case"]
    items = sorted(d.items(), key=lambda kv: kv[1])
    fig, ax = plt.subplots(figsize=(10, 5))
    ax.barh([k for k, _ in items], [v for _, v in items], color="C3")
    ax.set_xscale("symlog")
    ax.set_xlabel("LCP non-convergence warnings (symlog)")
    ax.set_title("LCP warnings per run (successful runs also have warnings)")
    ax.tick_params(axis="y", labelsize=6)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "lcp_summary.png"), dpi=150)
    plt.close(fig)


def main():
    fig_full_3d()
    fig_dynamics()
    fig_lcp_summary()
    fig_junction_zoom()
    fig_junction3_zoom()
    fig_progress()
    fig_bend_phase()
    fig_phase_outcome()
    fig_entry_timeline()
    print("figures ->", FIG)


if __name__ == "__main__":
    main()
