#!/usr/bin/env python
"""生成 config_frozen.json：从实际对象读取冻结配置，并记录文件 SHA256。"""
from __future__ import annotations

import hashlib
import json
import os
import platform
import sys
from dataclasses import asdict

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import diag_lib as L  # noqa: E402


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    inter = L.make_intervention()
    sim = inter.simulation
    out = {
        "created": "2026-11-22",
        "environment": {
            "python": sys.version.split()[0],
            "platform": platform.platform(),
            "sofa_root": os.environ.get("SOFA_ROOT"),
        },
        "physics": {
            "friction_mu": float(sim.friction),
            "dt_simulation": float(sim.dt_simulation),
            "lmd_contact_mm": float(sim.lmd_contact),
            "lmd_alarm_mm": float(sim.lmd_alarm),
            "lcp_build": bool(sim.lcp_build),
            "lcp_max_iterations": int(sim.lcp_max_iterations),
            "lcp_tolerance": 1e-4,
            "vessel_both_side": bool(sim.vessel_both_side),
            "substeps_per_env_step": int((1.0 / 7.5) / sim.dt_simulation),
            "effective_env_step_s": int((1.0 / 7.5) / sim.dt_simulation) * sim.dt_simulation,
            "image_frequency_hz": 7.5,
            "fluoroscopy_image_rot_zx": [20, 5],
        },
        "devices": {},
        "action_limits": np.asarray(inter.velocity_limits).tolist(),
        "vessel": {
            "mesh_path": inter.vessel_tree.mesh_path,
            "visu_mesh_path": inter.vessel_tree.visu_mesh_path,
            "insertion_position": np.asarray(inter.vessel_tree.insertion.position).tolist(),
            "insertion_direction": np.asarray(inter.vessel_tree.insertion.direction).tolist(),
            "collision_model_primitives": {
                "vessel": ["TriangleCollisionModel(moving=False, simulated=False)",
                           "LineCollisionModel(moving=False, simulated=False)"],
                "instrument": ["LineCollisionModel(proximity=0)", "PointCollisionModel(proximity=0)"],
                "contact_listener_1": "vessel_triangles x instrument_points",
                "contact_listener_2": "vessel_triangles x instrument_lines (unsupported primitive)",
            },
        },
        "reference_path": {
            "file": L.PATH_FILE,
            "provenance": (
                "gen_stitched_paths.py: 在 branches.json 中心线图上，以 ≤0.3mm 跨支点对"
                "和 ≤1.5mm 端点间隙建图，从 brain_branch_1 起点做 Dijkstra 最短路，"
                "再平滑得到 brain_branch_37_smoothed.npy。"
                "不是 CA-DFR / GVE 优化路径。"
            ),
            "sha256": sha256(L.PATH_FILE),
            "n_points": int(len(np.load(L.PATH_FILE))),
            "length_mm": float(np.sum(np.linalg.norm(
                np.diff(np.load(L.PATH_FILE).astype(float), axis=0), axis=1))),
            "target_sequence": L.TARGET_SEQUENCE,
        },
        "files_sha256": {
            p: sha256(p) for p in [
                os.path.join(L.ROOT, "repositories/stEVE/eve/intervention/monoplanestatic.py"),
                os.path.join(L.ROOT, "repositories/stEVE/eve/intervention/simulation/simulationmp.py"),
                os.path.join(L.ROOT, "repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py"),
                os.path.join(L.ROOT, "repositories/stEVE_bench/eve_bench/cerebrovascular.py"),
                os.path.join(L.ROOT, "repositories/stEVE_bench/eve_bench/pathfollowing.py"),
                L.BRANCH_JSON, L.COLLISION_OBJ, L.VISUAL_OBJ, L.PATH_FILE,
            ]
            if os.path.exists(p)
        },
    }
    # 运行时 SOFA 使用的是 FromMesh 写出的临时 mesh（rotation/scale 均为恒等）。
    # 验证它与源碰撞网格几何一致，避免“冻结的是另一个网格”。
    try:
        import pyvista as pv
        src = pv.read(L.COLLISION_OBJ)
        tmp = pv.read(inter.vessel_tree.mesh_path)
        rng = np.random.default_rng(0)
        idx = rng.choice(tmp.n_points, size=min(5000, tmp.n_points), replace=False)
        from scipy.spatial import cKDTree
        tree = cKDTree(np.asarray(src.points))
        d, _ = tree.query(np.asarray(tmp.points)[idx])
        out["vessel"]["runtime_temp_mesh"] = {
            "path": inter.vessel_tree.mesh_path,
            "source_sha256": sha256(L.COLLISION_OBJ),
            "temp_sha256": sha256(inter.vessel_tree.mesh_path),
            "source_points": int(src.n_points), "temp_points": int(tmp.n_points),
            "source_cells": int(src.n_cells), "temp_cells": int(tmp.n_cells),
            "bbox_max_abs_diff_mm": float(np.max(np.abs(
                np.asarray(src.bounds) - np.asarray(tmp.bounds)))),
            "sampled_vertex_max_dist_mm": float(np.max(d)),
        }
    except Exception as exc:  # noqa: BLE001
        out["vessel"]["runtime_temp_mesh"] = {"error": str(exc)}

    for dev in inter.devices:
        d = asdict(dev.sofa_device)
        out["devices"][dev.name] = {
            "velocity_limit": list(dev.velocity_limit),
            "color": list(dev.color),
            "sofa_device": d,
        }
    with open(os.path.join(HERE, "config_frozen.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print(json.dumps(out, ensure_ascii=False, indent=1)[:3000])


if __name__ == "__main__":
    main()
