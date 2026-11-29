#!/usr/bin/env python
"""汇总 sofas_physics_validation_v1 的结果并出图。"""
from __future__ import annotations

import csv
import json
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

_HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(_HERE, "results")


def load(case):
    with open(os.path.join(RES, f"{case}.json"), encoding="utf-8") as f:
        return json.load(f)


def summary():
    rows = []
    cases = ("wire_bent_v2", "cath_bent_v2",
             "wire_bent_noline_v1", "wire_noinstline_v1")
    for case in cases:
        d = load(case)
        R = d["records"]
        hold = [r for r in R if r["tag"].startswith("hold")]
        first = next((r for r in R if r["n_contacts_point"] > 0
                      or r["n_contacts_vline_line"] > 0
                      or r["n_contacts_vline_point"] > 0), None)
        prev = None
        if first is not None:
            i = R.index(first)
            prev = R[i - 1] if i > 0 else None
        clr = np.array([r["min_clearance"] for r in hold])
        r_dev = d["device_radius_mm"]
        rows.append({
            "case": case,
            "device": d["device"],
            "device_od_mm": 2 * r_dev,
            "tube_radius_mm": d["tube_radius_mm"],
            "first_contact_xtip_mm": None if first is None else first["xtip"],
            "first_contact_clearance_mm": None if first is None else first["min_clearance"],
            "prev_clearance_mm": None if prev is None else prev["min_clearance"],
            "hold_clearance_min_mm": float(clr.min()),
            "hold_clearance_mean_mm": float(clr.mean()),
            "hold_clearance_max_mm": float(clr.max()),
            "hold_point_tri_contacts": [r["n_contacts_point"] for r in hold],
            "hold_tri_line_contacts": [r["n_contacts_line_tri"] for r in hold],
            "hold_vline_point_contacts": [r["n_contacts_vline_point"] for r in hold],
            "hold_vline_line_contacts": [r["n_contacts_vline_line"] for r in hold],
            "outside_wall_points": int(max(r["n_coll_outside_wall"] for r in hold)),
            "max_chord_penetration_mm": float(max(r["max_chord_penetration"] for r in hold)),
            "physical_penetration_mm": float(r_dev - clr.mean()),
            "model_effective_radius_mm": float(clr.mean()),
        })
    with open(os.path.join(RES, "summary.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    return rows


def plot_clearance(rows):
    fig, ax = plt.subplots(figsize=(7.2, 4.2))
    styles = {
        "wire_bent_v2": dict(color="#1f5fbf", lw=4.0, alpha=0.45, marker="o", ms=3),
        "cath_bent_v2": dict(color="#c0392b", lw=1.4, alpha=0.95, marker="s", ms=3),
    }
    for case in ("wire_bent_v2", "cath_bent_v2"):
        d = load(case)
        R = d["records"]
        x = [r["xtip"] for r in R if np.isfinite(r["min_clearance"])]
        y = [r["min_clearance"] for r in R if np.isfinite(r["min_clearance"])]
        ax.plot(x, y, "-", **styles[case],
                label=f"{d['device']} (OD {2*d['device_radius_mm']:.3f} mm)")
    ax.axhline(0.15, color="k", ls="--", lw=1.2, label="LMD contactDistance = 0.15 mm")
    ax.axhline(0.1015, color="#1f5fbf", ls=":", lw=1.2, label="wire radius = 0.1015 mm")
    ax.axhline(0.25, color="#c0392b", ls=":", lw=1.2, label="catheter radius = 0.25 mm")
    ax.annotate("wire and catheter curves coincide", xy=(18.0, 0.152),
                xytext=(12.0, 0.30), fontsize=8,
                arrowprops=dict(arrowstyle="->", lw=0.8, color="0.3"))
    ax.set_xlabel("commanded insertion xtip (mm)")
    ax.set_ylabel("min centerline-to-wall clearance (mm)")
    ax.set_title("Stable clearance collapses to the global LMD skin (0.15 mm)")
    ax.set_ylim(0.0, 0.85)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7.5, loc="upper right")
    fig.tight_layout()
    p = os.path.join(RES, "fig_clearance.png")
    fig.savefig(p, dpi=180)
    plt.close(fig)
    return p


def plot_node_switch():
    d = load("node_switch_v1")
    R = d["records"]
    pulses, dxtip, dtip, nact, lag = [], [], [], [], []
    prev = None
    for r in R:
        tipx = r["tip"][0]
        if prev is None:
            prev = (r, tipx)
            continue
        pr, ptipx = prev
        pulses.append(len(pulses) + 1)
        dxtip.append(r["xtip"] - pr["xtip"])
        dtip.append(tipx - ptipx)
        nact.append(r["n_active_beam"])
        lag.append(r["xtip"] - (tipx + 2.0))
        prev = (r, tipx)
    fig, axes = plt.subplots(3, 1, figsize=(7.4, 6.4), sharex=True)
    axes[0].plot(pulses, dxtip, "-", color="#555", lw=1.2, label="commanded Δxtip (material)")
    axes[0].plot(pulses, dtip, "-", color="#1f5fbf", lw=1.2, label="actual Δtip (spatial)")
    axes[0].set_ylabel("per-pulse (mm)")
    axes[0].legend(fontsize=7.5)
    axes[0].grid(alpha=0.3)
    ax2 = axes[1]
    ax2.step(pulses, nact, where="post", color="#c0392b", lw=1.4, label="active beam nodes")
    ax2.set_ylabel("active beam nodes")
    ax2.grid(alpha=0.3)
    ax2.legend(fontsize=7.5, loc="upper left")
    ax3 = axes[2]
    ax3.plot(pulses, lag, "-", color="#6a3d9a", lw=1.2)
    ax3.set_ylabel("material − spatial (mm)")
    ax3.set_xlabel("0.2 mm pulse index")
    ax3.grid(alpha=0.3)
    fig.suptitle("0.2 mm material feed vs actual tip motion (straight tube, no contact)")
    fig.tight_layout()
    p = os.path.join(RES, "fig_node_switch.png")
    fig.savefig(p, dpi=180)
    plt.close(fig)
    return p


if __name__ == "__main__":
    rows = summary()
    for r in rows:
        print(json.dumps(r, ensure_ascii=False))
    print("fig:", plot_clearance(rows))
    print("fig:", plot_node_switch())
