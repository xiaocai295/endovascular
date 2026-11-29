"""器件尺度曲率（arc-length 重采样 + 高斯平滑）三臂对照。

点级三点外接圆曲率（geometry_three_arms.csv）会被 0.1 mm 折线拐点主导；
本表用固定弧长间隔重采样 + 高斯平滑后求 |d²r/ds²|，评估"器械真正感受到"的曲率尺度：
  sigma = 0.5 mm (≈1 mm 窗口) 与 sigma = 1.0 mm (≈2 mm 窗口，对应 J-tip 2 mm 弯曲半径)
边界采用 edge padding，s∈[3, L-3] mm，避免端点伪影。
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent


def arc(P):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])


def curv_smoothed(P, sigma_mm, step=0.05):
    s = arc(P)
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
    k = np.linalg.norm(dd, axis=1) / np.maximum(np.linalg.norm(d, axis=1) ** 3, 1e-12)
    m = (ss >= 3.0) & (ss <= s[-1] - 3.0)
    return k[m]


def main() -> int:
    man = json.load(open(ENDO / "data/ica_paths/brain_ca_dfr/manifest.json", encoding="utf-8"))
    entries = [e for e in man["paths"] if e.get("status") == "ok"]
    rows = []
    for e in entries:
        b = e["branch"]
        files = {
            "coarse": ENDO / f"data/ica_paths/brain/{b}_coarse.npy",
            "fixed": OUT / f"paths/{b}_fixed_ltto.npy",
            "cadfr": ENDO / e["out"],
        }
        for arm, f in files.items():
            P = np.load(f).astype(np.float64) * 1000.0
            r = {"branch": b, "arm": arm}
            for sig in (0.5, 1.0):
                k = curv_smoothed(P, sig)
                r[f"k_sig{sig}_p50"] = round(float(np.median(k)), 4)
                r[f"k_sig{sig}_p95"] = round(float(np.percentile(k, 95)), 4)
                r[f"k_sig{sig}_p99"] = round(float(np.percentile(k, 99)), 4)
                r[f"k_sig{sig}_max"] = round(float(k.max()), 4)
            rows.append(r)
            print(f"{b:18s} {arm:6s} sig1.0 p50={r['k_sig1.0_p50']:5.2f} "
                  f"p95={r['k_sig1.0_p95']:5.2f} p99={r['k_sig1.0_p99']:5.2f} "
                  f"max={r['k_sig1.0_max']:5.2f}", flush=True)

    with open(OUT / "results/device_scale_curvature.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("\n== aggregate (median over 26 branches) ==")
    for arm in ("coarse", "fixed", "cadfr"):
        sub = [r for r in rows if r["arm"] == arm]
        for col in ("k_sig0.5_p95", "k_sig0.5_p99", "k_sig1.0_p95", "k_sig1.0_p99",
                    "k_sig1.0_max"):
            v = np.array([r[col] for r in sub])
            print(f"  {arm:7s} {col:14s} median={np.median(v):5.3f} max={v.max():5.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
