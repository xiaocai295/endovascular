"""A02: 验证规划用 ESDF 的真实数学含义与精度（对照真实三角网格）。

对照对象：
  - data/brain/processed/esdf.npy（float32[Z,Y,X], m，band 2mm，outside=-0.5mm）
  - 碰撞网格 cerebral_collision.obj（mm）

只读取、不修改。输出 JSON 供审计报告引用。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial import cKDTree

ENDO = Path(__file__).resolve().parents[3]
PROC = ENDO / "data/brain/processed"
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
FRAMES = ENDO / "diagnostics/brain_first_bifurcation_navigation/results/round5_fix_full/failure_frames.npz"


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
                elif len(idx) == 4:
                    f.append([idx[0], idx[1], idx[2]])
                    f.append([idx[0], idx[2], idx[3]])
    return np.asarray(v), np.asarray(f, dtype=np.int64)


def closest_point_on_triangle(P, A, B, C):
    AB = B - A; AC = C - A; AP = P - A
    d1 = AB @ AP; d2 = AC @ AP
    if d1 <= 0 and d2 <= 0:
        return A
    BP = P - B; d3 = AB @ BP; d4 = AC @ BP
    if d3 >= 0 and d4 <= d3:
        return B
    vc = d1 * d4 - d3 * d2
    if vc <= 0 <= d1 and d3 <= 0:
        return A + AB * (d1 / (d1 - d3))
    CP = P - C; d5 = AB @ CP; d6 = AC @ CP
    if d6 >= 0 and d5 <= d6:
        return C
    vb = d5 * d2 - d1 * d6
    if vb <= 0 <= d2 and d6 <= 0:
        return A + AC * (d2 / (d2 - d6))
    va = d3 * d6 - d5 * d4
    if va <= 0 and (d4 - d3) >= 0 and (d5 - d6) >= 0:
        return B + (C - B) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)))
    den = 1.0 / (va + vb + vc)
    return A + AB * (vb * den) + AC * (vc * den)


def main():
    meta = yaml.safe_load((PROC / "meta.yaml").read_text())
    origin = np.asarray(meta["origin_xyz"], float) * 1000.0
    voxel = float(meta["voxel"]) * 1000.0
    shape = tuple(int(x) for x in meta["shape_zyx"])
    print(f"grid: origin_mm={origin} voxel_mm={voxel:.6f} shape_zyx={shape}")
    print(f"esdf_semantics: {meta.get('esdf_semantics')}")

    esdf = np.load(PROC / "esdf.npy", mmap_mode="r")
    occ = np.load(PROC / "occupancy.npy", mmap_mode="r")
    print(f"esdf dtype/shape: {esdf.dtype} {esdf.shape}")

    verts, tris = load_obj(MESH)
    tree = cKDTree(verts[tris].mean(axis=1))

    def to_idx(p):
        ix = (p[0] - origin[0]) / voxel
        iy = (p[1] - origin[1]) / voxel
        iz = (p[2] - origin[2]) / voxel
        return int(round(iz)), int(round(iy)), int(round(ix))

    def esdf_at(p):
        iz, iy, ix = to_idx(p)
        return float(esdf[iz, iy, ix])

    def true_dist(p):
        cand = tree.query_ball_point(p, 1.5)
        if not cand:
            return np.inf
        best = np.inf
        for t in cand:
            tp = verts[tris[t]]
            cp = closest_point_on_triangle(np.asarray(p, float), tp[0], tp[1], tp[2])
            best = min(best, float(np.linalg.norm(cp - np.asarray(p, float))))
        return best

    # 采样点：失败帧里全部 active 碰撞球中心
    frames = np.load(FRAMES, allow_pickle=True)
    coll = frames["after_coll"]
    act = frames["after_activated"]
    radii = frames["after_radii"]
    idx = np.where(act)[0]
    step = max(1, len(idx) // 120)
    sample = idx[::step]
    rows = []
    for i in sample:
        P = coll[i]
        d_true = true_dist(P)
        e = esdf_at(P)
        rows.append({"i": int(i), "p": P.tolist(), "esdf_mm": e,
                     "true_dist_mm": d_true, "ratio": (e / d_true) if d_true > 1e-9 else None})
    es = np.array([r["esdf_mm"] for r in rows])
    tr = np.array([r["true_dist_mm"] for r in rows])
    ok = np.isfinite(tr) & (tr > 0.02)
    err = es[ok] - tr[ok]
    print(f"\nsamples={len(rows)} (finite&true>0.02: {ok.sum()})")
    print(f"  esdf range          : {es.min():.4f} .. {es.max():.4f} mm")
    print(f"  true dist range     : {tr[ok].min():.4f} .. {tr[ok].max():.4f} mm")
    print(f"  err (esdf-true) mean: {err.mean():.4f}  median {np.median(err):.4f}  "
          f"p95 {np.percentile(np.abs(err),95):.4f}  max {np.abs(err).max():.4f}")
    print(f"  ratio mean          : {np.mean(es[ok]/tr[ok]):.4f} "
          f"p95 {np.percentile(es[ok]/tr[ok],95):.4f} max {np.max(es[ok]/tr[ok]):.4f}")

    # 城市街区度量的直接验证：在体素网格里沿对角线测量墙到点的 BFS 距离
    P = coll[idx[0]]
    iz, iy, ix = to_idx(P)
    win = 26
    sub = np.asarray(occ[iz - win:iz + win + 1, iy - win:iy + win + 1, ix - win:ix + win + 1])
    zz, yy, xx = np.nonzero(sub)
    if len(zz):
        man = np.abs(zz - win) + np.abs(yy - win) + np.abs(xx - win)
        euc = np.sqrt((zz - win) ** 2 + (yy - win) ** 2 + (xx - win) ** 2)
        cheb = np.maximum.reduce([np.abs(zz - win), np.abs(yy - win), np.abs(xx - win)])
        print(f"\nlocal wall voxels in 53^3 window: {len(zz)}")
        print(f"  min manhattan(vox)={man.min()} min euclid(vox)={euc.min():.3f} "
              f"min chebyshev(vox)={cheb.min()}")
        print(f"  esdf value here = {esdf[iz,iy,ix]:.6f} mm "
              f"= {esdf[iz,iy,ix]/voxel:.3f} vox")
        print("  => 若 esdf/voxel 等于 min manhattan，则确认为 6 邻域 BFS（城市街区）距离")

    out = ENDO / "diagnostics/engineering_audit_v1/results/a02_esdf_vs_mesh.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({
        "grid": {"origin_mm": origin.tolist(), "voxel_mm": voxel, "shape_zyx": list(shape)},
        "esdf_semantics": meta.get("esdf_semantics"),
        "esdf_band_mm": meta.get("esdf_band_mm"),
        "esdf_outside_trunc_m": meta.get("esdf_outside_trunc_m"),
        "n_samples": int(ok.sum()),
        "err_mm": {"mean": float(err.mean()), "median": float(np.median(err)),
                   "p95_abs": float(np.percentile(np.abs(err), 95)),
                   "max_abs": float(np.abs(err).max())},
        "ratio": {"mean": float(np.mean(es[ok] / tr[ok])),
                  "p95": float(np.percentile(es[ok] / tr[ok], 95)),
                  "max": float(np.max(es[ok] / tr[ok]))},
        "samples": rows[:40],
    }, indent=2, ensure_ascii=False))
    print(f"written: {out}")


if __name__ == "__main__":
    main()
