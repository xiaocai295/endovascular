"""三臂试点图（branch_75）：几何曲率/净空 + 物理推进/接触曲线。"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent
RES = OUT / "results/pilot_branch75"
FIG = OUT / "results/figures"
FIG.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(ENDO / "diagnostics/brain_navigation_physical_baseline/candidate_env"))
from vessel_safety import VesselSafety  # noqa: E402

ARMS = ["coarse", "fixed", "cadfr"]
COLORS = {"coarse": "#7f7f7f", "fixed": "#d62728", "cadfr": "#1f77b4"}
LABELS = {"coarse": "Coarse (raw route)", "fixed": "Fixed-LTTO", "cadfr": "CA-DFR"}
PATH_FILES = {
    "coarse": ENDO / "data/ica_paths/brain/brain_branch_75_coarse.npy",
    "fixed": OUT / "paths/brain_branch_75_fixed_ltto.npy",
    "cadfr": ENDO / "data/ica_paths/brain_ca_dfr/brain_branch_75_smoothed.npy",
}


def arclen(P):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])


def kappa_point(P):
    pts = np.asarray(P / 1000.0, float)
    N = len(pts)
    R = np.full(N, np.inf)
    p0, p1, p2 = pts[:-2], pts[1:-1], pts[2:]
    v01, v12, v02 = p1 - p0, p2 - p1, p2 - p0
    a, b, c = [np.linalg.norm(v, axis=1) for v in (v01, v12, v02)]
    cr = np.linalg.norm(np.cross(v01, v02), axis=1)
    valid = (a > 1e-9) & (b > 1e-9) & (c > 1e-9) & (cr > 1e-12)
    Ri = np.full(N - 2, 1e6)
    Ri[valid] = (a * b * c)[valid] / np.maximum(2 * cr[valid], 1e-24)
    R[1:-1] = Ri
    R[0], R[-1] = R[1], R[-2]
    return 1.0 / np.maximum(R, 1e-12) / 1e3


def kappa_device(P, sigma_mm=1.0, step=0.05):
    s = arclen(P)
    ss = np.arange(0.0, s[-1], step)
    Q = np.stack([np.interp(ss, s, P[:, i]) for i in range(3)], axis=1)
    sig = sigma_mm / step
    rad = max(1, int(3 * sig))
    x = np.arange(-rad, rad + 1)
    g = np.exp(-0.5 * (x / sig) ** 2)
    g /= g.sum()
    Qp = np.pad(Q, ((rad, rad), (0, 0)), mode="edge")
    Qs = np.stack([np.convolve(Qp[:, i], g, mode="valid") for i in range(3)], axis=1)
    d = np.gradient(Qs, step, axis=0)
    dd = np.gradient(d, step, axis=0)
    return np.linalg.norm(dd, axis=1) / np.maximum(np.linalg.norm(d, axis=1) ** 3, 1e-12), ss


def read_steps(arm):
    f = RES / f"branch75_{arm}_s0_steps.csv"
    if not f.exists():
        return None
    rows = list(csv.DictReader(open(f)))
    out = {}
    for k in rows[0]:
        vals = [r[k] for r in rows]
        try:
            out[k] = np.array([float(v) for v in vals])
        except ValueError:
            out[k] = vals
    return out


def rolling_max(k, s, win_mm=2.0):
    out = np.empty_like(k)
    for i in range(len(k)):
        m = np.abs(s - s[i]) <= win_mm
        out[i] = np.max(k[m]) if m.any() else k[i]
    return out


def main():
    saf = VesselSafety(ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj")

    fig, axes = plt.subplots(3, 1, figsize=(9.5, 9), sharex=True)
    for arm in ARMS:
        P = np.load(PATH_FILES[arm]).astype(float) * 1000.0
        s = arclen(P)
        axes[0].plot(s, rolling_max(kappa_point(P), s, 2.0), color=COLORS[arm], lw=1.0, label=LABELS[arm])
        kd, sd = kappa_device(P)
        axes[1].plot(sd, kd, color=COLORS[arm], lw=1.2, label=LABELS[arm])
        axes[2].plot(s, saf.query.signed_clearance(P), color=COLORS[arm], lw=1.2, label=LABELS[arm])
    axes[0].axhline(1.5, color="k", ls="--", lw=0.8, label="κ = 1.5 /mm")
    axes[0].set_ylabel("rolling max point κ, ±2 mm (1/mm)")
    axes[0].set_yscale("log")
    axes[0].set_title("branch_75: three reference paths (0–55 mm executed)")
    axes[0].legend(fontsize=8, ncol=2)
    axes[1].set_ylabel("device-scale κ, σ=1 mm (1/mm)")
    axes[1].legend(fontsize=8, ncol=2)
    axes[2].set_ylabel("wall clearance (mm)")
    axes[2].set_xlabel("arc length s (mm)")
    axes[2].axhline(0.2, color="k", ls="--", lw=0.8, label="0.2 mm")
    axes[2].legend(fontsize=8, ncol=2)
    for ax in axes:
        ax.axvline(55.0, color="g", ls=":", lw=1.0)
        ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(FIG / "fig1_geometry_branch75.png", dpi=160)
    plt.close(fig)

    data = {a: read_steps(a) for a in ARMS}
    avail = [a for a in ARMS if data[a] is not None]
    if not avail:
        print("no step data yet; geometry figure only")
        return
    fig, axes = plt.subplots(3, 1, figsize=(9.5, 9), sharex=True)
    for a in avail:
        d = data[a]
        axes[0].plot(d["t_sim_s"], d["s_mm"], color=COLORS[a], lw=1.6, label=LABELS[a])
        axes[1].plot(d["s_mm"], d["min_gap_mm"], color=COLORS[a], lw=1.2, label=LABELS[a])
        axes[2].plot(d["s_mm"], d["tri_sphere"], color=COLORS[a], lw=1.2, label=LABELS[a])
    axes[0].set_ylabel("path progress s (mm)")
    axes[0].set_xlabel("simulated time (s)")
    axes[0].set_title("branch_75: physical execution (same physics/controller/seed)")
    axes[0].legend(fontsize=8)
    axes[1].set_ylabel("min solid gap / step (mm)")
    axes[1].axhline(0.0, color="k", lw=0.6)
    axes[1].axhline(-0.02, color="r", ls="--", lw=0.8, label="tol −0.02 mm")
    axes[1].set_ylim(min(-0.05, float(np.nanmin([np.nanmin(data[a]["min_gap_mm"]) for a in avail])) - 0.02), None)
    axes[1].legend(fontsize=8)
    axes[2].set_ylabel("tri-sphere contacts / step")
    axes[2].set_xlabel("path progress s (mm)")
    axes[2].legend(fontsize=8)
    for ax in axes:
        ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(FIG / "fig2_execution_branch75.png", dpi=160)
    plt.close(fig)
    print("figures written to", FIG)


if __name__ == "__main__":
    main()
