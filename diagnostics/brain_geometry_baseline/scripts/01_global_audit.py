"""01: 原始 STL / 现有 OBJ 的全局几何审计（拓扑、面质量、坐标系与法向约定）。

输出: results/raw_mesh_audit.json, results/mesh_global_stats.json, /tmp/gb_cache/*.npz
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gbcommon as gb

OUT = gb.OUT_DIR / "results"
CACHE = Path("/tmp/gb_cache")
OUT.mkdir(parents=True, exist_ok=True)
CACHE.mkdir(parents=True, exist_ok=True)


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def main():
    stats = {}

    # ---------------- 原始 STL
    log("read raw STL ...")
    t = time.time()
    Vr, Fr = gb.read_binary_stl(gb.RAW_STL)
    log(f"raw STL read {time.time()-t:.1f}s: {len(Fr)} triangles / {Vr.shape[0]} soup vertices")

    log("weld raw STL ...")
    t = time.time()
    Vw, Fw = gb.weld(Vr, Fr, tol=1e-4)
    log(f"weld {time.time()-t:.1f}s: {len(Vw)} welded vertices")
    np.savez_compressed(CACHE / "raw_welded.npz", V=Vw.astype(np.float32), F=Fw.astype(np.int64))

    log("raw topology ...")
    t = time.time()
    topo_raw = gb.mesh_topology(Vw, Fw)
    log(f"topology {time.time()-t:.1f}s -> {topo_raw['n_components']} components, "
        f"boundary={topo_raw['n_boundary_edges']}, nonmanifold={topo_raw['n_nonmanifold_edges']}, "
        f"vol={topo_raw['signed_volume_mm3']:.1f}")
    stats["raw_stl"] = {
        "path": str(gb.RAW_STL),
        "n_triangles": int(len(Fr)),
        "n_vertices_soup": int(len(Vr)),
        "n_vertices_welded": int(len(Vw)),
        "bounds_min": Vr.min(0).tolist(),
        "bounds_max": Vr.max(0).tolist(),
        **{k: v for k, v in topo_raw.items() if k not in ("bounds_min", "bounds_max")},
    }

    log("raw face quality ...")
    t = time.time()
    stats["raw_stl"]["quality"] = gb.face_quality(Vw, Fw)
    log(f"face quality {time.time()-t:.1f}s")

    # ---------------- OBJ
    for key, path in (("collision_obj", gb.COLL_OBJ), ("visual_obj", gb.VISU_OBJ)):
        log(f"read {path.name} ...")
        V, F = gb.read_obj(path)
        topo = gb.mesh_topology(V, F)
        stats[key] = {
            "path": str(path),
            "n_vertices": int(len(V)),
            "n_faces": int(len(F)),
            "bounds_min": V.min(0).tolist(),
            "bounds_max": V.max(0).tolist(),
            **topo,
            "quality": gb.face_quality(V, F),
        }
        np.savez_compressed(CACHE / f"{key}.npz", V=V.astype(np.float32), F=F.astype(np.int64))
        log(f"  -> {len(V)} V / {len(F)} F; components={topo['n_components']} "
            f"boundary={topo['n_boundary_edges']} nonmanifold={topo['n_nonmanifold_edges']} "
            f"vol={topo['signed_volume_mm3']:.1f}")

    # ---------------- 坐标系/单位/法向约定核验
    log("check frame + normal convention ...")
    q_raw = gb.SurfaceQuery(Vw, Fw, "raw")
    q_col = gb.SurfaceQuery(
        *[np.load(CACHE / "collision_obj.npz")[k] for k in ("V", "F")], name="coll"
    )
    probes = {
        "insertion": [57.28, 86.30, 5.91],
        "branch1_mid": [79.73, 109.72, 35.06],
        "branch37_goal": [110.1958, 117.6725, 36.7270],
        "outside_far": [-50.0, -50.0, -50.0],
    }
    frame = {}
    for name, p in probes.items():
        p = np.asarray([p], float)
        d_raw = q_raw.signed_distance(p)[0]
        d_col = q_col.signed_distance(p)[0]
        frame[name] = {
            "point_mm": p[0].tolist(),
            "signed_dist_raw_mm": float(d_raw),
            "signed_dist_collision_mm": float(d_col),
        }
    stats["frame_and_normals"] = frame
    stats["normal_convention"] = {
        "raw_volume_sign": "outward" if topo_raw["signed_volume_mm3"] > 0 else "inward",
        "collision_volume_sign": "outward" if stats["collision_obj"]["signed_volume_mm3"] > 0 else "inward",
        "inside_positive": bool(frame["insertion"]["signed_dist_raw_mm"] > 0),
        "note": "signed_distance = dot(P-Q, face_normal)*|P-Q|; 原始/碰撞网格法向均朝管腔内侧时腔内为正",
    }

    with open(OUT / "mesh_global_stats.json", "w", encoding="utf-8") as f:
        json.dump(stats, f, indent=2, ensure_ascii=False)
    log(f"wrote {OUT/'mesh_global_stats.json'}")


if __name__ == "__main__":
    main()
