"""A04: 失败点邻域的真实二面角分布（边相邻面法向夹角），原始 STL vs 碰撞 OBJ。

用于回答：原始 STL 本身是否也存在同样的局部法向突跳？减面是否放大了它？
"""
from __future__ import annotations

import json
import struct
from collections import defaultdict
from pathlib import Path

import numpy as np

ENDO = Path(__file__).resolve().parents[3]
STL = ENDO / "data/brain/raw/brain_vascular.stl"
OBJ = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
P = np.array([79.55282892, 109.99741138, 35.98338961])


def load_binary_stl(path):
    with open(path, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        buf = f.read(n * 50)
    arr = np.frombuffer(buf, dtype=np.uint8).reshape(n, 50)
    return arr[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(np.float64)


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
    return np.asarray(v), np.asarray(f, dtype=np.int64)


def dihedral_stats(tri_pts, radius):
    """在 P 附近 radius 内，统计共享棱的两面法向夹角。"""
    c = tri_pts.mean(axis=1)
    sel = np.where(np.linalg.norm(c - P, axis=1) < radius)[0]
    if len(sel) == 0:
        return None
    tp = tri_pts[sel]
    # 用四舍五入到 1e-6 的顶点坐标做 edge key（无拓扑时唯一可行）
    key_of = {}
    keys = []
    for t in tp:
        ks = []
        for p in t:
            k = tuple(np.round(p, 5))
            if k not in key_of:
                key_of[k] = len(key_of)
            ks.append(key_of[k])
        keys.append(tuple(sorted(ks)))
    e2t = defaultdict(list)
    for i, (a, b, cc) in enumerate(keys):
        for e in ((a, b), (b, cc), (a, cc)):
            e2t[e].append(i)
    n = np.cross(tp[:, 1] - tp[:, 0], tp[:, 2] - tp[:, 0])
    n = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-30)
    angs = []
    for e, ts in e2t.items():
        if len(ts) == 2:
            cosv = float(np.clip(n[ts[0]] @ n[ts[1]], -1, 1))
            angs.append(float(np.degrees(np.arccos(cosv))))
    angs = np.asarray(angs)
    if len(angs) == 0:
        return {"n_tri": int(len(tp)), "n_edges": 0}
    return {
        "n_tri": int(len(tp)), "n_shared_edges": int(len(angs)),
        "dihedral_mean_deg": float(angs.mean()),
        "dihedral_median_deg": float(np.median(angs)),
        "dihedral_p95_deg": float(np.percentile(angs, 95)),
        "dihedral_max_deg": float(angs.max()),
        "frac_dihedral_gt_20deg": float((angs > 20).mean()),
        "frac_dihedral_gt_40deg": float((angs > 40).mean()),
    }


def main():
    out = {}
    tri_raw = load_binary_stl(STL)
    V, F = load_obj(OBJ)
    tri_obj = V[F]
    for name, tri in (("raw_stl", tri_raw), ("collision_obj", tri_obj)):
        for r in (0.5, 1.0, 2.0):
            st = dihedral_stats(tri, r)
            out[f"{name}_r{r}"] = st
            if st and st.get("n_shared_edges"):
                print(f"[{name}] r={r}mm  n_tri={st['n_tri']:5d} edges={st['n_shared_edges']:5d} "
                      f"dihedral mean={st['dihedral_mean_deg']:6.2f} p95={st['dihedral_p95_deg']:6.2f} "
                      f"max={st['dihedral_max_deg']:6.2f}  >20deg={st['frac_dihedral_gt_20deg']:.3f} "
                      f">40deg={st['frac_dihedral_gt_40deg']:.3f}")
    # 面片尺寸
    for name, tri in (("raw_stl", tri_raw), ("collision_obj", tri_obj)):
        c = tri.mean(axis=1)
        sel = np.linalg.norm(c - P, axis=1) < 1.0
        tp = tri[sel]
        e = np.stack([np.linalg.norm(tp[:, 1] - tp[:, 0], axis=1),
                      np.linalg.norm(tp[:, 2] - tp[:, 1], axis=1),
                      np.linalg.norm(tp[:, 0] - tp[:, 2], axis=1)], axis=1).ravel()
        out[f"{name}_edge_r1"] = {"mean": float(e.mean()),
                                  "p95": float(np.percentile(e, 95)),
                                  "max": float(e.max())}
        print(f"[{name}] r=1mm edge: mean={e.mean():.4f} p95={np.percentile(e,95):.4f} max={e.max():.4f}")
    p = ENDO / "diagnostics/engineering_audit_v1/results/a04_dihedral.json"
    p.write_text(json.dumps(out, indent=2, ensure_ascii=False))
    print("written", p)


if __name__ == "__main__":
    main()
