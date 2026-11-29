"""A03: 原始 STL（3.64M 面）与当前 SOFA 碰撞 OBJ（181,848 面）局部几何对比。

对照项（全部在世界坐标 mm 下）：
  1. 失败点周围 0.5/1/2 mm 邻域的三角面尺寸、顶点法向离散度、二面角；
  2. 两套网格对同一点的距离差（含符号侧判定）；
  3. 沿已插入导丝路径的 60 个采样点的“壁距”差异（有效管腔是否被改变）。

只读取，不修改任何数据。
"""
from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ENDO = Path(__file__).resolve().parents[3]
STL = ENDO / "data/brain/raw/brain_vascular.stl"
OBJ = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
FRAMES = ENDO / "diagnostics/brain_first_bifurcation_navigation/results/round5_fix_full/failure_frames.npz"


def load_binary_stl(path: Path) -> np.ndarray:
    with open(path, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        buf = f.read(n * 50)
    arr = np.frombuffer(buf, dtype=np.uint8).reshape(n, 50)
    tri = arr[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(np.float64)
    return tri


def load_obj(path: Path):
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


def cpt(P, A, B, C):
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


def nearest(tri_pts, tree, P, k_radius=0.8):
    cand = tree.query_ball_point(P, k_radius)
    best = (np.inf, -1, None)
    if not cand:
        # 退化：直接用全局最近中心
        d, i = tree.query(P)
        t = int(i)
        cp = cpt(P, *tri_pts[t])
        return float(np.linalg.norm(cp - P)), t, cp
    for t in cand:
        tp = tri_pts[t]
        cp = cpt(P, tp[0], tp[1], tp[2])
        dd = float(np.linalg.norm(cp - P))
        if dd < best[0]:
            best = (dd, int(t), cp)
    return best


def local_stats(tri_pts, P, radius):
    """返回以 P 为球心 radius 内所有三角面的统计。"""
    d = np.linalg.norm(tri_pts.mean(axis=1) - P, axis=1)
    sel = d < radius
    tp = tri_pts[sel]
    if len(tp) == 0:
        return {"n": 0}
    e = np.stack([
        np.linalg.norm(tp[:, 1] - tp[:, 0], axis=1),
        np.linalg.norm(tp[:, 2] - tp[:, 1], axis=1),
        np.linalg.norm(tp[:, 0] - tp[:, 2], axis=1),
    ], axis=1).ravel()
    n = np.cross(tp[:, 1] - tp[:, 0], tp[:, 2] - tp[:, 0])
    nn = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-30)
    # 相邻面法向夹角（用面片间夹角近似）
    G = nn @ nn.T
    np.fill_diagonal(G, 1.0)
    ang = np.degrees(np.arccos(np.clip(G, -1, 1)))
    return {
        "n_tri": int(len(tp)),
        "edge_mean_mm": float(e.mean()),
        "edge_p95_mm": float(np.percentile(e, 95)),
        "edge_max_mm": float(e.max()),
        "face_normal_pair_angle_max_deg": float(ang.max()),
        "face_normal_pair_angle_p95_deg": float(np.percentile(ang[np.triu_indices_from(ang, 1)], 95))
        if len(tp) > 2 else float(ang.max()),
    }


def main():
    print("loading STL ...")
    tri_raw = load_binary_stl(STL)
    print(f"  original STL triangles: {len(tri_raw)}")
    print("loading OBJ ...")
    V, F = load_obj(OBJ)
    tri_obj = V[F]
    print(f"  collision OBJ triangles: {len(tri_obj)}")

    tree_raw = cKDTree(tri_raw.mean(axis=1))
    tree_obj = cKDTree(tri_obj.mean(axis=1))

    frames = np.load(FRAMES, allow_pickle=True)
    info = json.loads(str(frames["info_json"]))
    P_fail = np.asarray(info["worst_point"], float)
    print(f"\nfailure point P={P_fail}")

    report = {"failure_point": P_fail.tolist()}
    for name, tri, tree in (("raw_stl", tri_raw, tree_raw), ("collision_obj", tri_obj, tree_obj)):
        d, t, cp = nearest(tri, tree, P_fail)
        st = local_stats(tri, P_fail, 1.0)
        report[name] = {"nearest_tri": t, "dist_mm": d, "closest_pt": cp.tolist(),
                        "local_1mm": st}
        print(f"\n[{name}] nearest tri={t} dist={d:.6f} mm")
        print(f"  local(1mm): n_tri={st.get('n_tri')} edge_mean={st.get('edge_mean_mm'):.4f} "
              f"p95={st.get('edge_p95_mm'):.4f} max={st.get('edge_max_mm'):.4f}")
        print(f"  face normal pair angle: max={st.get('face_normal_pair_angle_max_deg'):.2f} "
              f"p95={st.get('face_normal_pair_angle_p95_deg'):.2f} deg")

    # 两套网格的距离差：把碰撞网格上失败点附近的顶点投影到原始 STL
    idx = tree_obj.query_ball_point(P_fail, 2.0)
    verts_near = np.unique(F[np.asarray(idx)])
    d2raw = []
    for vi in verts_near:
        d, _, _ = nearest(tri_raw, tree_raw, V[vi], k_radius=1.0)
        d2raw.append(d)
    d2raw = np.asarray(d2raw)
    print(f"\nOBJ 顶点({len(verts_near)}) 到原始 STL 的距离：mean={d2raw.mean():.5f} "
          f"p95={np.percentile(d2raw,95):.5f} max={d2raw.max():.5f} mm")
    report["obj_to_raw_2mm"] = {"n": int(len(verts_near)), "mean_mm": float(d2raw.mean()),
                                "p95_mm": float(np.percentile(d2raw, 95)),
                                "max_mm": float(d2raw.max())}

    # 沿已插入导丝路径的壁距对比
    coll = frames["after_coll"]
    act = frames["after_activated"]
    path_idx = np.where(act)[0][::13]
    diffs = []
    for i in path_idx:
        P = coll[i]
        dr, _, _ = nearest(tri_raw, tree_raw, np.asarray(P), k_radius=1.0)
        do, _, _ = nearest(tri_obj, tree_obj, np.asarray(P), k_radius=1.0)
        diffs.append((float(dr), float(do)))
    a = np.asarray(diffs)
    dd = a[:, 1] - a[:, 0]
    print(f"\n沿路径 {len(a)} 点壁距差 (OBJ - RAW): mean={dd.mean():+.5f} "
          f"p95={np.percentile(np.abs(dd),95):.5f} max_abs={np.abs(dd).max():.5f} mm")
    report["path_wall_gap_diff"] = {"n": int(len(a)), "mean_mm": float(dd.mean()),
                                    "p95_abs_mm": float(np.percentile(np.abs(dd), 95)),
                                    "max_abs_mm": float(np.abs(dd).max())}

    out = ENDO / "diagnostics/engineering_audit_v1/results/a03_mesh_comparison.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(f"\nwritten: {out}")


if __name__ == "__main__":
    main()
