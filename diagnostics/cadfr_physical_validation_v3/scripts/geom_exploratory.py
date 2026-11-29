"""补充几何描述量（探索性，不替代论文正式判据）。

对每条已保存路径计算：
  * 点级曲率（0.1 mm 重采样，angle/ds）的 κ_max / κ_p95 / κ_p99 / κ_mean
  * κ_max 出现位置（弧长比例）与超过 1.5 /mm 的点比例
  * 器械尺度曲率：2 mm 与 5 mm 滑动窗口转角/窗口弧长 的 max / mean
  * 抖动幅度：路径相对 5 mm 移动平均的最大横向偏差
这些量用于解释“点级曲率是否对物理执行有预测力”，不作为正式可行性判据。

输出 results/geometry_exploratory.csv
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
STEP = 0.1


def resample(P, step=STEP):
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
    L = float(s[-1])
    n = max(2, int(round(L / step)) + 1)
    q = np.linspace(0, L, n)
    Q = np.stack([np.interp(q, s, P[:, i]) for i in range(3)], axis=1)
    Q[0], Q[-1] = P[0], P[-1]
    return Q, q


def kappa_point(P, step=0.1):
    Q, q = resample(P, step)
    if Q.shape[0] < 3:
        return np.zeros(1), q
    e0 = Q[1:-1] - Q[:-2]
    e1 = Q[2:] - Q[1:-1]
    n0 = np.linalg.norm(e0, axis=1)
    n1 = np.linalg.norm(e1, axis=1)
    u0 = e0 / np.maximum(n0, 1e-12)[:, None]
    u1 = e1 / np.maximum(n1, 1e-12)[:, None]
    ang = np.arccos(np.clip(np.sum(u0 * u1, axis=1), -1.0, 1.0))
    ds = 0.5 * (n0 + n1)
    k = np.zeros(Q.shape[0])
    k[1:-1] = ang / np.maximum(ds, 1e-12)
    k[0], k[-1] = k[1], k[-2]
    return k, q


def kappa_window(P, win_mm, step=0.25):
    Q, q = resample(P, step)
    if Q.shape[0] < 4 or q[-1] < win_mm + step:
        return np.zeros(1)
    T = np.diff(Q, axis=0)
    T /= np.maximum(np.linalg.norm(T, axis=1, keepdims=True), 1e-12)
    ang = np.arccos(np.clip(np.sum(T[:-1] * T[1:], axis=1), -1.0, 1.0))
    cum = np.concatenate([[0.0], np.cumsum(ang)])
    mid = 0.5 * (q[1:-1] + q[2:])
    vals = []
    for c in np.arange(win_mm * 0.5, q[-1] - win_mm * 0.5, 0.5):
        i0 = int(np.searchsorted(mid, c - win_mm * 0.5, "left"))
        i1 = int(np.searchsorted(mid, c + win_mm * 0.5, "right"))
        if i1 > i0:
            vals.append((cum[i1] - cum[i0]) / win_mm)
    return np.asarray(vals) if vals else np.zeros(1)


def jitter(P, win_mm=5.0):
    Q, q = resample(P, 0.1)
    if Q.shape[0] < 5:
        return 0.0
    # 5 mm 移动平均
    k = int(round(win_mm / STEP))
    if k < 3:
        return 0.0
    ker = np.ones(k) / k
    S = np.stack([np.convolve(Q[:, i], ker, mode="same") for i in range(3)], axis=1)
    d = np.linalg.norm(Q - S, axis=1)
    # 去掉两端卷积边界
    m = k
    return float(d[m:-m].max()) if d.size > 2 * m else float(d.max())


def main() -> int:
    man = json.load(open(OUT / "query_manifest.json", encoding="utf-8"))
    rows = []
    for q in man["queries"]:
        qid = q["query_id"]
        for arm in ("coarse", "fixed", "rule", "cadfr"):
            f = OUT / "paths" / qid / f"{arm}.npy"
            if not f.is_file():
                continue
            P = np.load(f).astype(float) * 1000.0
            k, s = kappa_point(P)
            imax = int(np.argmax(k))
            k2 = kappa_window(P, 2.0)
            k5 = kappa_window(P, 5.0)
            rows.append({
                "query_id": qid, "arm": arm,
                "length_mm": round(float(s[-1]), 3),
                "kappa_max": round(float(k.max()), 5),
                "kappa_p95": round(float(np.percentile(k, 95)), 5),
                "kappa_p99": round(float(np.percentile(k, 99)), 5),
                "kappa_mean": round(float(k.mean()), 5),
                "kappa_max_at_frac": round(float(s[imax] / max(s[-1], 1e-9)), 4),
                "frac_points_gt_1p5": round(float(np.mean(k > 1.5)), 4),
                "kappa_win2_max": round(float(k2.max()), 5),
                "kappa_win2_mean": round(float(k2.mean()), 5),
                "kappa_win5_max": round(float(k5.max()), 5),
                "kappa_win5_mean": round(float(k5.mean()), 5),
                "jitter_5mm_max_mm": round(jitter(P), 4),
            })
    out = OUT / "results/geometry_exploratory.csv"
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {out} ({len(rows)} rows)")
    hdr = f"{'query':12s} {'arm':7s} {'kmax':>6} {'@frac':>6} {'%>1.5':>6} {'kw2max':>7} {'kw5max':>7} {'kw5mean':>7} {'jit':>6}"
    print(hdr)
    for r in rows:
        print(f"{r['query_id']:12s} {r['arm']:7s} {r['kappa_max']:6.2f} {r['kappa_max_at_frac']:6.2f} "
              f"{r['frac_points_gt_1p5']*100:6.1f} {r['kappa_win2_max']:7.3f} {r['kappa_win5_max']:7.3f} "
              f"{r['kappa_win5_mean']:7.3f} {r['jitter_5mm_max_mm']:6.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
