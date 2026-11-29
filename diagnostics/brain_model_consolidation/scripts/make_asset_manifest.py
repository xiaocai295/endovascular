"""生成 endovascular 内部 brain 资产 manifest，并用加载器自校验。"""
from __future__ import annotations

import csv
import hashlib
import json
import sys
from pathlib import Path

import yaml

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
sys.path.insert(0, str(ENDO / "repositories/stEVE_bench"))
from eve_bench import brain_assets  # noqa: E402

CSV = ENDO / "diagnostics/brain_model_consolidation/asset_copy_verification.csv"


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 22), b""):
            h.update(chunk)
    return h.hexdigest()


ROLE_MAP = {
    "raw_stl": ("raw_stl", "mm", "world_head", "RAW"),
    "grid_meta": ("grid_meta", "m", "voxel_grid", "ACTIVE"),
    "lumen_mask": ("inside", "bool_zyx", "voxel_grid", "ACTIVE"),
    "wall_mask": ("occupancy", "bool_zyx", "voxel_grid", "ACTIVE"),
    "band_esdf": ("esdf", "m", "voxel_grid", "ACTIVE"),
    "centerline_vtp": ("centerline_vtp", "m", "world_head", "ACTIVE"),
    "centerline_points": ("centerline_m", "m", "world_head", "ACTIVE"),
    "centerline_feats": ("centerline_m_feats", "m", "world_head", "ACTIVE"),
    "centerline_graph": ("centerline_graph", "m", "world_head", "ACTIVE"),
    "virtual_obstacles": ("obstacles", "m", "voxel_grid", "ACTIVE"),
    "scene_manifest": ("scene_manifest_source", "mixed", "mixed", "ARCHIVED_SOURCE"),
}

SOFA = {
    "sofa_collision_obj": ("repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj",
                           "mm", "world_head", "ACTIVE_COLLISION"),
    "sofa_visual_obj": ("repositories/stEVE_bench/data/cerebrovascular/cerebral_visual.obj",
                        "mm", "world_head", "ACTIVE_VISUAL_ONLY"),
    "sofa_branches_json": ("repositories/stEVE_bench/data/cerebrovascular/branches.json",
                           "mm", "world_head", "ACTIVE"),
}


def main():
    rows = list(csv.DictReader(open(CSV)))
    assets = {}
    for r in rows:
        key, units, frame, role = ROLE_MAP[r["role"]]
        p = ENDO / r["dst"].split("/endovascular/")[-1]
        assets[key] = {
            "path": str(p.relative_to(ENDO)),
            "sha256": r["dst_sha256"],
            "size_bytes": p.stat().st_size,
            "units": units,
            "frame": frame,
            "role": role,
            "source": r["src"],
            "status": "COPIED_VERIFIED" if r["status"] == "COPIED_VERIFIED" else r["status"],
        }
    for key, (rel, units, frame, role) in SOFA.items():
        p = ENDO / rel
        assets[key] = {
            "path": rel,
            "sha256": sha256(p),
            "size_bytes": p.stat().st_size,
            "units": units,
            "frame": frame,
            "role": role,
            "source": "endovascular (pre-existing SOFA scene data)",
            "status": "EXISTING_VERIFIED",
        }

    with open(ENDO / "data/brain/processed/meta.yaml", encoding="utf-8") as f:
        meta = yaml.safe_load(f)

    manifest = {
        "schema_version": "endovascular_brain_assets_v1",
        "project": "endovascular",
        "generated": "2026-11-24",
        "policy": {
            "paths_relative_to": "endovascular root",
            "no_symlinks": True,
            "no_glob_or_latest_file": True,
            "no_fallback_to_other_projects": True,
        },
        "assets": assets,
        "scene": {
            "collision_mesh": "sofa_collision_obj",
            "visual_mesh": "sofa_visual_obj",
            "branches": "sofa_branches_json",
            "insertion_mm": [57.28, 86.30, 5.91],
            "insertion_direction": [-0.33, 0.41, 0.85],
            "normal_convention": "inward",
            "grid": {
                "meta_asset": "grid_meta",
                "origin_mm": [float(x) * 1000.0 for x in meta["origin_xyz"]],
                "voxel_mm": float(meta["voxel"]) * 1000.0,
                "shape_zyx": [int(x) for x in meta["shape_zyx"]],
                "axis_order": "ZYX",
            },
        },
        "forbidden_patterns": [
            "absolute paths",
            ".. path traversal",
            "glob / sorted-by-mtime mesh lookup",
            "fallback from smoothed to raw path",
            "using cerebral_visual.obj as collision",
            "loading brain assets from vascular_navigation at runtime",
        ],
    }
    out = ENDO / "data/brain/asset_manifest.json"
    with open(out, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)
    print("wrote", out)
    verified = brain_assets.verify_all(force_sha=False)
    print("verify_all OK:", len(verified), "assets")
    sp = brain_assets.scene_paths(verify=True)
    print("scene:", {k: str(v) for k, v in sp.items() if isinstance(v, Path)})


if __name__ == "__main__":
    main()
