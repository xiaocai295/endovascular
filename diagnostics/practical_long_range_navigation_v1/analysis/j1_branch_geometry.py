"""J1 分叉几何：入射支 b1、目标支 b156、竞争支 b155 的真实中心线方向与管腔半径。

只读 branches.json + 参考路径，不跑物理。
"""
from __future__ import annotations

import json
import os

import numpy as np

ROOT = "/data1/wangtao/lerobot_training/endovascular"
BR = os.path.join(ROOT, "repositories/stEVE_bench/data/cerebrovascular/branches.json")
REF = os.path.join(ROOT, "data/ica_paths/brain_ca_dfr/brain_branch_137_smoothed.npy")


def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def tangent_at(p, i, k=5):
    i0, i1 = max(0, i - k), min(len(p) - 1, i + k)
    return unit(p[i1] - p[i0])


def main():
    d = json.load(open(BR))
    br = {b["name"].replace("brain_branch_", "b"): b for b in d["branches"]}
    P = np.load(REF) * 1000.0
    s = arc(P)
    j1 = 66.8229

    def info(name):
        b = br[name]
        c = np.asarray(b["coordinates"], float)
        r = np.asarray(b["radii"], float)
        return c, r

    for name in ("b1", "b155", "b156", "b153", "b137"):
        c, r = info(name)
        print(f"{name}: n={len(c)} len={arc(c)[-1]:.2f}mm r[min/med/max]="
              f"{r.min():.3f}/{np.median(r):.3f}/{r.max():.3f} "
              f"start={np.round(c[0],2).tolist()} end={np.round(c[-1],2).tolist()}")

    c1, _ = info("b1")
    c5, r5 = info("b155")
    c6, r6 = info("b156")
    # 交汇点：b1 末端
    jp = c1[-1]
    i = int(np.clip(np.searchsorted(s, j1), 0, len(s) - 1))
    print(f"\nJ1 参考路径点 {np.round(P[i],3).tolist()}  b1[-1]={np.round(jp,3).tolist()} "
          f"距离 {np.linalg.norm(P[i]-jp):.3f} mm")

    d_in = tangent_at(c1, len(c1) - 1)
    d6 = tangent_at(c6, 0)
    d5 = tangent_at(c5, 0)
    t_ref = tangent_at(P, i)
    t_ref_post = unit(P[min(len(P)-1, i+20)] - P[i])

    def ang(a, b):
        return float(np.degrees(np.arccos(np.clip(np.dot(unit(a), unit(b)), -1, 1))))

    print(f"b1 末端方向        {np.round(d_in,3).tolist()}")
    print(f"b156 起始方向      {np.round(d6,3).tolist()}")
    print(f"b155 起始方向      {np.round(d5,3).tolist()}")
    print(f"参考路径 J1 切线   {np.round(t_ref,3).tolist()}  之后 2mm {np.round(t_ref_post,3).tolist()}")
    print(f"\nangle(b1_in, b156) = {ang(d_in,d6):.2f} deg")
    print(f"angle(b1_in, b155) = {ang(d_in,d5):.2f} deg")
    print(f"angle(b156, b155)  = {ang(d6,d5):.2f} deg")
    print(f"angle(ref_tan, b156) = {ang(t_ref,d6):.2f} deg")
    print(f"angle(ref_tan, b155) = {ang(t_ref,d5):.2f} deg")

    # b155 / b156 在交汇点附近 3mm 的走向（更稳健）
    for k in (3, 10, 20):
        k = min(k, len(c5) - 1, len(c6) - 1)
        v5 = unit(c5[k] - c5[0])
        v6 = unit(c6[k] - c6[0])
        print(f"  k={k}: angle(b155_secant, b156_secant)={ang(v5,v6):.2f} deg "
              f"angle(ref_tan,b155)={ang(t_ref,v5):.2f} angle(ref_tan,b156)={ang(t_ref,v6):.2f}")

    # 参考路径在 J1 之后的 1/2/4 mm 点的方向
    for L in (0.5, 1.0, 2.0, 4.0):
        jj = int(np.clip(np.searchsorted(s, j1 + L), 0, len(s) - 1))
        v = unit(P[jj] - P[i])
        print(f"  ref secant +{L}mm: angle vs ref_tan {ang(t_ref,v):.2f} deg  "
              f"vs b156 {ang(v,d6):.2f}  vs b155 {ang(v,d5):.2f}")

    # 分支距离：tip 若沿参考路径走，与 b155 / b156 中心线的最近距离
    for a in (60, 62, 64, 66, 66.8, 67.5, 68, 70, 72):
        jj = int(np.clip(np.searchsorted(s, a), 0, len(s) - 1))
        p = P[jj]
        d155 = float(np.min(np.linalg.norm(c5 - p, axis=1)))
        d156 = float(np.min(np.linalg.norm(c6 - p, axis=1)))
        print(f"  arc {a:5.1f}: |p-b155|={d155:6.3f}  |p-b156|={d156:6.3f}  "
              f"r155={r5[int(np.argmin(np.linalg.norm(c5-p,axis=1)))]:.3f} "
              f"r156={r6[int(np.argmin(np.linalg.norm(c6-p,axis=1)))]:.3f}")


if __name__ == "__main__":
    main()
