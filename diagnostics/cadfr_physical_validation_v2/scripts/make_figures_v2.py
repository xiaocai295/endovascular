"""V2 图：逐查询三臂的曲率、间隙与法向载荷曲线。"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
RES = OUT / "results"
FIG = RES / "figures"
FIG.mkdir(parents=True, exist_ok=True)

QUERIES = ["Q1_b126_hc", "Q2_b22_bif", "Q3_b0_narrow"]
ARMS = ["coarse", "cadfr", "fixed"]
COLORS = {"coarse": "#7f7f7f", "cadfr": "#1f77b4", "fixed": "#d62728"}
LABELS = {"coarse": "Coarse", "cadfr": "CA-DFR", "fixed": "Fixed-LTTO"}


def kappa(P):
    pts = P / 1000.0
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


def main():
    for q in QUERIES:
        fig, axes = plt.subplots(3, 1, figsize=(9, 8.5), sharex=False)
        any_data = False
        for arm in ARMS:
            f = RES / f"{q}_{arm}.npz"
            if not f.exists():
                continue
            d = np.load(f)
            P = d["local_path"].astype(float)
            k = kappa(P)
            s_path = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
            axes[0].plot(s_path, k, color=COLORS[arm], lw=1.0, label=LABELS[arm])
            s = d["s"].astype(float)
            gap = d["gap"].astype(float)
            load = d["load"].astype(float)
            if s.size:
                axes[1].plot(s, gap, color=COLORS[arm], lw=1.2, label=LABELS[arm])
                axes[2].plot(s, load, color=COLORS[arm], lw=1.2, label=LABELS[arm])
                any_data = True
        axes[0].set_ylabel("κ (1/mm)")
        axes[0].axhline(1.5, color="k", ls="--", lw=0.8)
        axes[0].legend(fontsize=8)
        axes[0].set_title(f"{q}: local reference geometry and physical execution")
        axes[1].set_ylabel("min solid gap / step (mm)")
        axes[1].axhline(0.0, color="k", lw=0.6)
        axes[1].axhline(-0.02, color="r", ls="--", lw=0.8)
        axes[1].legend(fontsize=8)
        axes[2].set_ylabel("mean normal load (mN)")
        axes[2].set_xlabel("local arc length s (mm)")
        axes[2].legend(fontsize=8)
        for ax in axes:
            ax.grid(alpha=0.25)
        fig.tight_layout()
        fig.savefig(FIG / f"{q}.png", dpi=150)
        plt.close(fig)
        print("saved", FIG / f"{q}.png", "data" if any_data else "geometry-only")


if __name__ == "__main__":
    main()
