"""02: 原始 STL vs 当前碰撞 OBJ 的双向表面距离、关键分支截面与参考路径间隙。

输出:
  results/surface_distance_stats.json
  results/surface_distance_samples.npz   (逐点采样，供出图)
  mesh_comparison.csv                    (diagnostics 根目录)
  branch_geometry_comparison.csv         (diagnostics 根目录)
  path_clearance_comparison.csv          (diagnostics 根目录)
"""
from __future__ import annotations

import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gbcommon as gb

OUT = gb.OUT_DIR / "results"
TOP = gb.OUT_DIR
CACHE = Path("/tmp/gb_cache")

KEY_BRANCHES = ["brain_branch_1", "brain_branch_156", "brain_branch_48",
                "brain_branch_49", "brain_branch_51", "brain_branch_116",
                "brain_branch_65", "brain_branch_37"]


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def pct(a):
    a = np.asarray(a, dtype=float)
    a = a[np.isfinite(a)]
    if not len(a):
        return {}
    return {
        "n": int(len(a)),
        "min": float(a.min()),
        "p05": float(np.percentile(a, 5)),
        "p50": float(np.percentile(a, 50)),
        "p95": float(np.percentile(a, 95)),
        "p99": float(np.percentile(a, 99)),
        "max": float(a.max()),
        "mean": float(a.mean()),
    }


def main():
    t0 = time.time()
    raw = np.load(CACHE / "raw_welded.npz")
    Vr, Fr = raw["V"], raw["F"]
    coll = np.load(CACHE / "collision_obj.npz")
    Vc, Fc = coll["V"], coll["F"]
    log(f"loaded raw {len(Vr)}V/{len(Fr)}F, collision {len(Vc)}V/{len(Fc)}F")

    log("build queries ...")
    q_raw = gb.SurfaceQuery(Vr, Fr, "raw")
    q_col = gb.SurfaceQuery(Vc, Fc, "coll")
    log(f"queries ready ({time.time()-t0:.1f}s)")

    # ---------------- A. 碰撞顶点 -> 原始表面（简化误差）
    log("collision vertices -> raw surface ...")
    Q, d_c2r, cid_r = q_raw.closest(Vc)
    n_r = q_raw.face_normals[cid_r]
    s_c2r = np.sign(np.einsum("ij,ij->i", Vc - Q, n_r)) * d_c2r
    # 原始表面朝向内腔 => 碰撞顶点落在腔内为正、落在管壁外为负
    log(f"  c2r: median {np.median(d_c2r):.4f} p95 {np.percentile(d_c2r,95):.4f} "
        f"p99 {np.percentile(d_c2r,99):.4f} max {d_c2r.max():.4f} mm")

    # ---------------- B. 原始表面 -> 碰撞表面（是否丢失细节/小血管）
    log("raw surface sample -> collision surface ...")
    # 面积加权采样 400k 点
    rng = np.random.default_rng(0)
    tri = Vr[Fr].astype(np.float64)
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    n_s = 400_000
    idx = rng.choice(len(Fr), size=n_s, p=area / area.sum())
    u = rng.random(n_s)
    v = rng.random(n_s)
    flip = u + v > 1
    u[flip] = 1 - u[flip]
    v[flip] = 1 - v[flip]
    P = tri[idx, 0] + u[:, None] * (tri[idx, 1] - tri[idx, 0]) + v[:, None] * (tri[idx, 2] - tri[idx, 0])
    Q2, d_r2c, cid_c = q_col.closest(P)
    n_c = q_col.face_normals[cid_c]
    s_r2c = np.sign(np.einsum("ij,ij->i", P - Q2, n_c)) * d_r2c
    log(f"  r2c: median {np.median(d_r2c):.4f} p95 {np.percentile(d_r2c,95):.4f} "
        f"p99 {np.percentile(d_r2c,99):.4f} max {d_r2c.max():.4f} mm")

    np.savez_compressed(
        OUT / "surface_distance_samples.npz",
        d_c2r=d_c2r.astype(np.float32),
        s_c2r=s_c2r.astype(np.float32),
        d_r2c=d_r2c.astype(np.float32),
        s_r2c=s_r2c.astype(np.float32),
        raw_sample=P.astype(np.float32),
    )

    stats = {
        "collision_vertices_to_raw": {
            "unsigned": pct(d_c2r),
            "signed_inward_positive": pct(s_c2r),
            "n_abs_gt_0p1": int((d_c2r > 0.1).sum()),
            "n_abs_gt_0p2": int((d_c2r > 0.2).sum()),
            "n_abs_gt_0p5": int((d_c2r > 0.5).sum()),
            "frac_abs_gt_0p1": float((d_c2r > 0.1).mean()),
        },
        "raw_surface_to_collision": {
            "unsigned": pct(d_r2c),
            "signed_inward_positive": pct(s_r2c),
            "n_abs_gt_0p1": int((d_r2c > 0.1).sum()),
            "n_abs_gt_0p2": int((d_r2c > 0.2).sum()),
            "n_abs_gt_0p5": int((d_r2c > 0.5).sum()),
            "frac_abs_gt_0p1": float((d_r2c > 0.1).mean()),
            "hausdorff_mm": float(d_r2c.max()),
        },
    }

    # ---------------- C. 面质量对比表
    with open(TOP / "mesh_comparison.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["mesh", "role", "n_faces", "n_vertices", "median_edge_mm", "p95_edge_mm",
                    "p99_edge_mm", "max_edge_mm", "p95_aspect", "p99_aspect",
                    "p95_dihedral_deg", "p99_dihedral_deg", "max_dihedral_deg",
                    "boundary_edges", "nonmanifold_edges", "components", "signed_volume_mm3"])
        for name, role, path in (
            ("raw_stl", "truth", gb.RAW_STL),
            ("cerebral_collision.obj", "SOFA collision", gb.COLL_OBJ),
            ("cerebral_visual.obj", "SOFA visual (not collision)", gb.VISU_OBJ),
        ):
            if name == "raw_stl":
                V, F = Vr, Fr
                d = json.load(open(OUT / "mesh_global_stats.json"))["raw_stl"]
            else:
                key = "collision_obj" if "collision" in name else "visual_obj"
                V, F = (Vc, Fc) if key == "collision_obj" else tuple(
                    np.load(CACHE / "visual_obj.npz")[k] for k in ("V", "F"))
                d = json.load(open(OUT / "mesh_global_stats.json"))[key]
            q = d["quality"]
            w.writerow([name, role, d["n_faces"], d.get("n_vertices", d.get("n_vertices_welded")),
                        f"{q['edge_len_mm']['p50']:.4f}", f"{q['edge_len_mm']['p95']:.4f}",
                        f"{q['edge_len_mm']['p99']:.4f}", f"{q['edge_len_mm']['max']:.4f}",
                        f"{q['aspect_ratio']['p95']:.2f}", f"{q['aspect_ratio']['p99']:.2f}",
                        f"{q['dihedral_angle_deg']['p95']:.2f}", f"{q['dihedral_angle_deg']['p99']:.2f}",
                        f"{q['dihedral_angle_deg']['max']:.2f}",
                        d["n_boundary_edges"], d["n_nonmanifold_edges"], d["n_components"],
                        f"{d['signed_volume_mm3']:.2f}"])

    # ---------------- D. 关键分支 + 参考路径
    branches = gb.load_branches()
    esdf = gb.ESDFField()
    branch_rows = []
    path_rows = []

    for bname in KEY_BRANCHES:
        b = gb.branch_by_name(branches, bname)
        P = np.asarray(b["coordinates"], dtype=np.float64)
        radii = np.asarray(b["radii"], dtype=np.float64)
        tangents = np.gradient(P, axis=0)
        log(f"branch {bname}: {len(P)} centerline pts")

        _, p2raw, _ = q_raw.closest(P)
        _, p2col, _ = q_col.closest(P)
        e2raw = np.abs(esdf.sample(P))
        r_raw = np.empty(len(P)); r_col = np.empty(len(P))
        for i in range(len(P)):
            r_raw[i], _ = q_raw.cross_section_radius(P[i], tangents[i], 48)
            r_col[i], _ = q_col.cross_section_radius(P[i], tangents[i], 48)

        branch_rows.append({
            "branch": bname,
            "n_points": len(P),
            "length_mm": float(b["length_mm"]),
            "branch_radius_min_mm": float(radii.min()),
            "branch_radius_mean_mm": float(radii.mean()),
            "centerline_to_raw_wall_min_mm": float(p2raw.min()),
            "centerline_to_raw_wall_median_mm": float(np.median(p2raw)),
            "centerline_to_coll_wall_min_mm": float(p2col.min()),
            "centerline_to_coll_wall_median_mm": float(np.median(p2col)),
            "section_rmin_raw_min_mm": float(np.nanmin(r_raw)),
            "section_rmin_raw_median_mm": float(np.nanmedian(r_raw)),
            "section_rmin_coll_min_mm": float(np.nanmin(r_col)),
            "section_rmin_coll_median_mm": float(np.nanmedian(r_col)),
            "section_rmin_delta_median_mm": float(np.nanmedian(r_col - r_raw)),
            "section_rmin_delta_min_mm": float(np.nanmin(r_col - r_raw)),
            "section_rmin_delta_max_mm": float(np.nanmax(r_col - r_raw)),
            "path_wall_gap_raw_min_mm": float(p2raw.min()),
            "path_wall_gap_coll_min_mm": float(p2col.min()),
            "esdf_abs_median_mm": float(np.nanmedian(e2raw)),
        })

        # 生产参考路径（brain_stitched smoothed, mm）
        ppath = gb.load_stitched_path(bname)
        s = gb.arclen(ppath)
        tg = np.gradient(ppath, axis=0)
        _, pr_raw, _ = q_raw.closest(ppath)
        _, pr_col, _ = q_col.closest(ppath)
        pr_esdf = esdf.sample(ppath)
        for i in range(len(ppath)):
            path_rows.append({
                "branch": bname,
                "point_index": i,
                "arc_mm": float(s[i]),
                "x_mm": float(ppath[i, 0]),
                "y_mm": float(ppath[i, 1]),
                "z_mm": float(ppath[i, 2]),
                "dist_to_raw_wall_mm": float(pr_raw[i]),
                "dist_to_coll_wall_mm": float(pr_col[i]),
                "wall_gap_delta_mm": float(pr_col[i] - pr_raw[i]),
                "esdf_mm": float(pr_esdf[i]) if np.isfinite(pr_esdf[i]) else float("nan"),
            })
        log(f"  raw rmin {np.nanmin(r_raw):.3f}/{np.nanmedian(r_raw):.3f} "
            f"coll rmin {np.nanmin(r_col):.3f}/{np.nanmedian(r_col):.3f} "
            f"path gap raw min {pr_raw.min():.3f} coll min {pr_col.min():.3f}")

    with open(TOP / "branch_geometry_comparison.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(branch_rows[0].keys()))
        w.writeheader(); w.writerows(branch_rows)

    with open(TOP / "path_clearance_comparison.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(path_rows[0].keys()))
        w.writeheader(); w.writerows(path_rows)

    # 路径汇总
    for bname in KEY_BRANCHES:
        rows = [r for r in path_rows if r["branch"] == bname]
        d = np.array([r["wall_gap_delta_mm"] for r in rows])
        stats.setdefault("path_wall_gap_delta", {})[bname] = pct(d)
    stats["path_wall_gap_delta"]["ALL"] = pct([r["wall_gap_delta_mm"] for r in path_rows])

    with open(OUT / "surface_distance_stats.json", "w", encoding="utf-8") as f:
        json.dump(stats, f, indent=2, ensure_ascii=False)
    log(f"done ({time.time()-t0:.1f}s)")


if __name__ == "__main__":
    main()
