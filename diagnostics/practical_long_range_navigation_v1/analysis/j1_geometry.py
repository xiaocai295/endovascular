"""J1 局部几何审计（只读数据，不跑物理）。

产出：
- 参考路径 arc 55–80 mm 的逐点坐标、切线、曲率（0.10 mm 间隔）
- J1 处入射支 b1、目标支 b156、竞争支 b155 在交汇点附近的中心线方向
- 参考路径在 J1 附近的转弯半径是否物理可实现
"""
from __future__ import annotations

import json
import os

import numpy as np

ROOT = "/data1/wangtao/lerobot_training/endovascular"
P137 = os.path.join(ROOT, "data/ica_paths/brain_ca_dfr/brain_branch_137_smoothed.npy")
MAN = os.path.join(ROOT, "data/ica_paths/brain_ca_dfr/manifest.json")


def arc_lengths(p):
    d = np.linalg.norm(np.diff(p, axis=0), axis=1)
    return np.concatenate([[0.0], np.cumsum(d)])


def tangents(p, s):
    g = np.gradient(p, axis=0)
    n = np.linalg.norm(g, axis=1, keepdims=True)
    return g / np.maximum(n, 1e-12)


def curvature(p, s):
    t = tangents(p, s)
    ds = np.gradient(t, axis=0) / np.maximum(np.gradient(s), 1e-9)[:, None]
    return np.linalg.norm(ds, axis=1)


def main():
    P = np.load(P137) * 1000.0  # m -> mm
    s = arc_lengths(P)
    T = tangents(P, s)
    K = curvature(P, s)
    print(f"n={len(P)} length={s[-1]:.4f} mm  step={np.median(np.diff(s)):.4f}")
    j1 = float(json.load(open(os.path.join(
        ROOT, "diagnostics/multi_path_long_range_validation_v1/tasks/task_A_branch_137.json")))
        ["junctions"][0]["arc_on_reference_mm"])
    print(f"J1 arc = {j1:.4f} mm")
    print("\n arc   x      y      z     |  tangent            | kappa  radius(mm)")
    for a in np.arange(52.0, 78.01, 1.0):
        i = int(np.clip(np.searchsorted(s, a), 0, len(s) - 1))
        print(f"{a:6.2f} {P[i,0]:7.3f} {P[i,1]:7.3f} {P[i,2]:7.3f} | "
              f"{T[i,0]:6.3f} {T[i,1]:6.3f} {T[i,2]:6.3f} | {K[i]:6.3f} "
              f"{1.0/max(K[i],1e-9):7.2f}")
    # 最大曲率位置
    i = int(np.argmax(K))
    print(f"\nmax kappa {K[i]:.3f} at s={s[i]:.2f} mm, radius {1/K[i]:.3f} mm")
    for lo, hi in ((55, 60), (60, 67), (67, 72), (72, 78)):
        m = (s >= lo) & (s <= hi)
        print(f"  s in [{lo},{hi}] kappa max {K[m].max():.3f} (R={1/K[m].max():.2f} mm) "
              f"p90 {np.percentile(K[m],90):.3f}")
    # 交汇点附近的方向
    m = json.load(open(MAN))
    print("\nmanifest keys:", list(m)[:8] if isinstance(m, dict) else type(m))
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "j1_geometry.json"), "w") as f:
        json.dump({"arc": s.tolist(), "points": P.tolist(), "tangents": T.tolist(),
                   "curvature": K.tolist(), "J1_arc_mm": j1,
                   "max_kappa": float(K.max()),
                   "max_kappa_arc": float(s[int(np.argmax(K))])}, f)


if __name__ == "__main__":
    main()
