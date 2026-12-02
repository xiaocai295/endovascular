"""量化 G2 在 J1 的实际横向偏移：分解到“目标支侧 / 竞争支侧”。

只读 run_nav.json 与 branches.json。判断在侧向跳变前后，尖端横向偏移沿
b156 侧（目标）与 b155 侧（竞争）各是多少，从而给出“需要多少横向预置”的量化依据。
"""
from __future__ import annotations

import json
import os

import numpy as np

ROOT = "/data1/wangtao/lerobot_training/endovascular"
BR = os.path.join(ROOT, "repositories/stEVE_bench/data/cerebrovascular/branches.json")
REF = os.path.join(ROOT, "data/ica_paths/brain_ca_dfr/brain_branch_137_smoothed.npy")
RUN = os.path.join(ROOT, "diagnostics/junction_coupled_control_v1/runs/g2_controller")


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def main():
    d = json.load(open(BR))
    br = {b["name"].replace("brain_branch_", "b"): np.asarray(b["coordinates"], float)
          for b in d["branches"]}
    P = np.load(REF) * 1000.0
    s = arc(P)
    jp = np.asarray([79.73020935058594, 109.72022247314453, 35.061405181884766])
    out_b155 = unit(br["b155"][0] - jp)
    out_b156 = unit(br["b156"][0] - jp)
    # 目标侧 = 与 b156 外向正交于切线方向的分量
    i = int(np.clip(np.searchsorted(s, 66.82), 0, len(s) - 1))
    t = unit(P[min(len(P) - 1, i + 5)] - P[max(0, i - 5)])
    side156 = unit(out_b156 - float(np.dot(out_b156, t)) * t)
    side155 = unit(out_b155 - float(np.dot(out_b155, t)) * t)
    print(f"切线 {np.round(t,3).tolist()}")
    print(f"b156 外向 {np.round(out_b156,3).tolist()}  目标侧(⊥切线) {np.round(side156,3).tolist()}")
    print(f"b155 外向 {np.round(out_b155,3).tolist()}  竞争侧(⊥切线) {np.round(side155,3).tolist()}")
    print(f"两侧夹角 {np.degrees(np.arccos(np.clip(np.dot(side156, side155), -1, 1))):.1f} deg")
    print("\nstep  arc    lat   proj_b156  proj_b155   tip")
    rows = json.load(open(os.path.join(RUN, "run_nav.json")))["records"]
    for r in rows:
        if not (120 <= r["step"] <= 134):
            continue
        p = np.asarray(r["tip_pos_mm"], float)
        i = int(np.clip(np.searchsorted(s, r["arc_mm"]), 0, len(s) - 1))
        pref = P[i]
        vec = p - pref
        print(f"{r['step']:4d} {r['arc_mm']:6.2f} {r['lateral_mm']:5.2f} "
              f"{float(np.dot(vec, side156)):9.3f} {float(np.dot(vec, side155)):9.3f}  "
              f"[{p[0]:7.3f},{p[1]:7.3f},{p[2]:7.3f}]")


if __name__ == "__main__":
    main()
