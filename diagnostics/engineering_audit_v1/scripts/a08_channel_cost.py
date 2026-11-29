"""A08: 三条接触通道的候选图元数量估算（窄相工作量），基于失败帧真实状态。

对每个激活碰撞球（r=0.1015，alarm=0.5），统计距离球心 < alarm+r 的
血管三角面 / 棱 / 顶点数量。BVHNarrowPhase 的配对规模与此同阶。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ENDO = Path(__file__).resolve().parents[3]
OBJ = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
FRAMES = ENDO / "diagnostics/brain_first_bifurcation_navigation/results/round5_fix_full/failure_frames.npz"
ALARM, CD = 0.5, 0.02


def load_obj(path):
    v, f = [], []
    with open(path) as fh:
        for line in fh:
            if line.startswith("v "):
                p = line.split()
                v.append((float(p[1]), float(p[2]), float(p[3])))
            elif line.startswith("f "):
                idx = [int(t.split("/")[0]) - 1 for t in line.split()[1:]]
                if len(idx) == 3:
                    f.append(idx)
    return np.asarray(v, dtype=np.float64), np.asarray(f, dtype=np.int64)


def main():
    V, F = load_obj(OBJ)
    pairs = set()
    for t in F:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            pairs.add((min(a, b), max(a, b)))
    E = np.asarray(sorted(pairs))
    ttree = cKDTree(V[F].mean(axis=1))
    etree = cKDTree(V[E].mean(axis=1))
    ptree = cKDTree(V)

    frames = np.load(FRAMES, allow_pickle=True)
    coll = frames["after_coll"]
    rad = frames["after_radii"]
    act = frames["after_activated"]
    idx = np.where(act)[0]

    nt = nl = npp = 0
    per = []
    for i in idx:
        P = coll[i]
        R = float(rad[i])
        s = ALARM + R
        a = len(ttree.query_ball_point(P, s))
        b = len(etree.query_ball_point(P, s))
        c = len(ptree.query_ball_point(P, s))
        nt += a; nl += b; npp += c
        per.append((a, b, c))
    per = np.asarray(per)
    out = {
        "n_active_spheres": int(len(idx)),
        "sphere_radius_range": [float(rad[idx].min()), float(rad[idx].max())],
        "alarmDistance": ALARM, "contactDistance": CD,
        "candidate_pairs": {
            "triangle": int(nt), "line": int(nl), "point": int(npp),
        },
        "per_sphere_mean": {"triangle": float(per[:, 0].mean()),
                            "line": float(per[:, 1].mean()),
                            "point": float(per[:, 2].mean())},
        "per_sphere_p95": {"triangle": float(np.percentile(per[:, 0], 95)),
                           "line": float(np.percentile(per[:, 1], 95)),
                           "point": float(np.percentile(per[:, 2], 95))},
        "point_over_triangle_ratio": float(npp / max(nt, 1)),
        "line_over_triangle_ratio": float(nl / max(nt, 1)),
    }
    print(json.dumps(out, indent=2, ensure_ascii=False))
    p = ENDO / "diagnostics/engineering_audit_v1/results/a08_channel_cost.json"
    p.write_text(json.dumps(out, indent=2, ensure_ascii=False))
    print("written", p)


if __name__ == "__main__":
    main()
