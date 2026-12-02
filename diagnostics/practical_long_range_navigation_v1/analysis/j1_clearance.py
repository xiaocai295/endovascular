"""J1 附近管腔净空剖面（复用工程自身的 SurfaceQuery，与安全层同一量测基准）。

只读网格与路径，不跑物理。输出参考路径的无符号净空 = 到最近三角面距离。
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

ROOT = "/data1/wangtao/lerobot_training/endovascular"
CAND = os.path.join(ROOT, "diagnostics/brain_first_bifurcation_navigation/candidate_env")
sys.path.insert(0, CAND)
sys.path.insert(0, os.path.join(ROOT, "repositories/stEVE"))
sys.path.insert(0, os.path.join(ROOT, "repositories/stEVE_bench"))

from vessel_safety_v2 import SurfaceQuery, read_obj  # noqa: E402

MESH = os.path.join(ROOT, "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj")
REF = os.path.join(ROOT, "data/ica_paths/brain_ca_dfr/brain_branch_137_smoothed.npy")
REF75 = os.path.join(ROOT, "data/ica_paths/brain_ca_dfr/brain_branch_75_smoothed.npy")


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def main():
    V, F = read_obj(MESH)
    print("mesh", V.shape, F.shape)
    q = SurfaceQuery(V, F, "collision")
    out = {}
    for tag, path, step in (("b137", REF, 0.5), ("b75", REF75, 1.0)):
        P = np.load(path) * 1000.0
        s = arc(P)
        arcs, cl = [], []
        for a in np.arange(56.0, 76.001, step):
            i = int(np.clip(np.searchsorted(s, a), 0, len(s) - 1))
            arcs.append(float(a)); cl.append(P[i])
        Q, _, _ = q.closest(np.asarray(cl))
        d = np.linalg.norm(np.asarray(cl) - Q, axis=1)
        out[tag] = {"arc": arcs, "clearance": d.tolist()}
        print(f"\n== {tag} ==")
        for a, dd in zip(arcs, d):
            print(f"{a:6.1f}  {dd:7.4f}")
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "j1_clearance.json"), "w") as f:
        json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
