"""05: 资产清单 + SHA256 + scene_manifest 一致性 + 版本状态。

输出: existing_asset_inventory.csv, active_asset_manifest.json,
      obsolete_asset_inventory.csv（均在 diagnostics 根目录）
"""
from __future__ import annotations

import csv
import hashlib
import json
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gbcommon as gb

OUT = gb.OUT_DIR / "results"
TOP = gb.OUT_DIR
ROOT = gb.ROOT


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def sha256(p: Path, chunk=1 << 22) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        while True:
            b = f.read(chunk)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def rel(p: Path) -> str:
    try:
        return str(p.relative_to(ROOT))
    except ValueError:
        return str(p)


def main():
    with open(gb.SCENE_MANIFEST, encoding="utf-8") as f:
        scene = json.load(f)
    brain = scene["scenes"]["brain"]
    declared = dict(brain.get("asset_files_sha256", {}))
    declared.update(brain.get("raw_files_sha256", {}))
    log(f"scene_manifest brain assets: {len(declared)}")

    entries = []

    def add(path: Path, role: str, status: str, units: str, frame: str,
            consumed_by: str, notes: str = "", declared_key: str | None = None):
        if not path.exists():
            entries.append({
                "path": rel(path), "role": role, "status": status,
                "size_bytes": "", "mtime_utc": "", "sha256": "",
                "manifest_sha256": "", "hash_match": "MISSING",
                "units": units, "frame": frame, "consumed_by": consumed_by,
                "notes": notes,
            })
            return
        h = sha256(path)
        mh = declared.get(declared_key or path.name, "")
        match = "MATCH" if mh and mh == h else ("MISMATCH" if mh else "NOT_DECLARED")
        entries.append({
            "path": rel(path), "role": role, "status": status,
            "size_bytes": path.stat().st_size,
            "mtime_utc": datetime.fromtimestamp(path.stat().st_mtime, timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "sha256": h, "manifest_sha256": mh, "hash_match": match,
            "units": units, "frame": frame, "consumed_by": consumed_by,
            "notes": notes,
        })

    # ---- RAW
    add(gb.RAW_STL, "raw anatomical surface", "RAW", "mm", "world (head)",
        "convert_brain_scene.py / vessel_esdf_preprocess.py",
        "3,636,992 triangles; watertight; inward normals", "brain_vascular.stl")

    # ---- PROCESSED (brain)
    proc_files = [
        ("meta.yaml", "grid metadata", "ACTIVE", "m", "grid", "vessel_esdf_preprocess.py; SOFA loader uses branches instead"),
        ("inside.npy", "voxel lumen mask", "ACTIVE", "bool ZYX", "grid", "vascular_navigation planning"),
        ("occupancy.npy", "voxel wall shell", "ACTIVE", "bool ZYX", "grid", "vascular_navigation planning"),
        ("esdf.npy", "BAND-ESDF", "ACTIVE", "m", "grid", "LTTO / planning cost"),
        ("centerline.vtp", "centerline surface", "ACTIVE", "m", "world", "visualization / planning"),
        ("centerline_m.npy", "centerline points", "ACTIVE", "m", "world", "planning"),
        ("centerline_m_feats.npy", "centerline features", "ACTIVE", "m", "world", "planning"),
        ("centerline_graph.json", "topology graph (157 branches)", "ACTIVE", "m", "world", "convert_brain_scene.py -> branches.json"),
        ("obstacles.yaml", "virtual obstacles", "ACTIVE", "m", "grid", "planning"),
        ("pairs_100.json", "benchmark pairs", "ACTIVE", "-", "world", "benchmark"),
        ("path_coarse.npy", "coarse planning path", "ARCHIVED", "m", "world", "legacy planning demo"),
        ("path_coarse_meta.json", "coarse path metadata", "ARCHIVED", "-", "world", "legacy planning demo"),
        ("path_start_goal.npy", "start/goal demo", "ARCHIVED", "m", "world", "legacy planning demo"),
    ]
    for name, role, status, units, frame, used in proc_files:
        add(gb.PROCESSED / name, role, status, units, frame, used,
            "hashed in scene_manifest" if name in declared else "")

    # ---- manifests
    add(gb.SCENE_MANIFEST, "frozen scene manifest", "ACTIVE", "-", "-",
        "all planning/benchmark entrypoints", "status=frozen, generated 2026-09-23")
    add(ROOT / "vascular_navigation/data/manifests/split_manifest_anatomy_loo_v1.json",
        "anatomy LOO split", "ACTIVE", "-", "-", "benchmark")

    # ---- SOFA scene data
    add(gb.COLL_OBJ, "SOFA collision mesh", "ACTIVE", "mm", "world (head)",
        "cerebrovascular.py FromMesh(mesh=...)", "5.0% of raw triangles (95% reduction)")
    add(gb.VISU_OBJ, "SOFA visual mesh (NOT collision)", "ACTIVE_VISUAL", "mm", "world (head)",
        "cerebrovascular.py FromMesh(visu_mesh=...)", "1.0% of raw triangles; must never be used as collision")
    add(gb.BRANCHES_JSON, "SOFA branch centerlines + radii", "ACTIVE", "mm", "world (head)",
        "cerebrovascular.py / pathfinder.py", "157 branches, derived from centerline_graph.json")

    # ---- reference paths
    stitched = gb.STITCHED_DIR
    add(stitched / "manifest.json", "production reference path manifest", "ACTIVE", "mm", "world (head)",
        "MechanicalThrombectomy_train.py --path-manifest default", "44 status=ok entries")
    for p in sorted(stitched.glob("*.npy")):
        status = "ACTIVE" if p.name.endswith("_smoothed.npy") else "ACTIVE_METADATA"
        note = ("consumed by ReferencePathSet" if status == "ACTIVE"
                else "naming anchor only; loader appends _smoothed")
        add(p, "stitched reference path", status, "mm", "world (head)",
            "ReferencePathSet (loads *_smoothed.npy)", note)

    brain_paths = ROOT / "endovascular/data/ica_paths/brain"
    for p in sorted(brain_paths.glob("*.npy")):
        if p.name.endswith("_smoothed.npy"):
            add(p, "CA-DFR/LTTO smoothed path", "ARCHIVED", "m", "world (head)",
                "diagnostics only", "superseded by brain_stitched; retained as comparison")
        else:
            add(p, "CA-DFR/LTTO raw path", "DEPRECATED", "m", "world (head)",
                "none in production",
                "curvature over physical limit; do not train on raw (special case: brain_branch_37)"
                if p.name == "brain_branch_37.npy" else "curvature over physical limit")

    for p in sorted((ROOT / "endovascular/data/ica_paths/brain_feasible").glob("*.npy")):
        add(p, "early feasibility path", "ARCHIVED", "mm", "world (head)",
            "none in production", "superseded by brain_stitched")

    add(ROOT / "endovascular/data/ica_paths/brain_wire_only_train/manifest.json",
        "wire-only train manifest", "ACTIVE", "mm", "world (head)",
        "MechanicalThrombectomy_train.py --path-manifest (wire-only benchmark)")
    add(ROOT / "endovascular/data/ica_paths/brain_wire_only_val/manifest.json",
        "wire-only val manifest", "ACTIVE", "mm", "world (head)",
        "MechanicalThrombectomy_train.py --eval-path-manifest")
    add(ROOT / "endovascular/data/ica_paths/brain_feasible/manifest.json",
        "early feasibility path subset", "ARCHIVED", "mm", "world (head)",
        "none in production", "2 branches only; superseded by brain_stitched")

    # ---- code
    code = [
        ("endovascular/convert_brain_scene.py", "mesh/branches converter", "ACTIVE",
         "produces cerebral_collision.obj / cerebral_visual.obj / branches.json"),
        ("endovascular/repositories/stEVE_bench/eve_bench/cerebrovascular.py", "SOFA environment", "ACTIVE",
         "loads collision OBJ + branches.json"),
        ("endovascular/repositories/stEVE_bench/eve_bench/pathfinder.py", "reference path loader", "ACTIVE",
         "loads *_smoothed.npy only, no raw fallback"),
        ("endovascular/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py", "SOFA simulation", "ACTIVE",
         "BeamAdapter scene; production collision = Point/Line (no SphereCollisionModel)"),
        ("endovascular/repositories/stEVE/eve/intervention/monoplanestatic.py", "episode logic", "ACTIVE",
         "at_tree_end insertion clamp (per-step, not latched)"),
        ("endovascular/repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py",
         "training entry", "ACTIVE", "default manifest = brain_stitched/manifest.json"),
        ("endovascular/gen_stitched_paths.py", "stitched path generator", "ACTIVE",
         "builds brain_stitched paths from branches.json graph"),
        ("vascular_navigation/src/vascular_navigation/preprocessing/vessel_esdf_preprocess.py",
         "ESDF preprocess", "ACTIVE", "generated processed/brain arrays"),
        ("vascular_navigation/src/vascular_navigation/preprocessing/vessel_centerline_graph.py",
         "centerline graph", "ACTIVE", "generated centerline_graph.json"),
        ("vascular_navigation/scripts/preprocess/freeze_scene_manifests.py", "manifest freezer", "ACTIVE",
         "produced scene_manifest.json"),
    ]
    for relp, role, status, note in code:
        add(ROOT / relp, role, status, "-", "-", "production", note)

    # ---- candidates (unapplied)
    add(ROOT / "endovascular/diagnostics/device_collision_resolution_v3/integration.patch",
        "v3 radius-aware collision patch (unapplied)", "CANDIDATE", "-", "-",
        "none (not applied)", "git apply --check passes; contains safety latch bug (see dependency_check.md)")
    add(ROOT / "endovascular/diagnostics/device_collision_resolution_v3/cpp/DiagMultiAdaptiveBeamMapping.cpp",
        "v3 C++ radius writer (unapplied)", "CANDIDATE", "-", "-", "none (not applied)")
    add(ROOT / "endovascular/diagnostics/device_collision_resolution_v1/results/tube_coarse_R0.6_n16_ds2.0.obj",
        "v3 D2 coarse tube geometry", "ARCHIVED", "mm", "local", "candidate collision-response evidence")

    # ---- write inventory
    OUT.mkdir(parents=True, exist_ok=True)
    with open(TOP / "existing_asset_inventory.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(entries[0].keys()))
        w.writeheader(); w.writerows(entries)
    log(f"wrote existing_asset_inventory.csv ({len(entries)} rows)")

    # ---- active asset manifest
    def info(p: Path, **extra):
        d = {
            "path": str(p.resolve()),
            "sha256": sha256(p) if p.exists() else None,
            "size_bytes": p.stat().st_size if p.exists() else None,
        }
        d.update(extra)
        return d

    manifest = {
        "schema_version": "brain_geometry_baseline_v1",
        "status": "offline_validated_2026-11-24",
        "single_source_of_truth": True,
        "raw": info(gb.RAW_STL, role="RAW",
                    note="181,849,684 bytes; 3,636,992 triangles; SHA256 matches scene_manifest"),
        "grid": {
            "meta": info(gb.PROCESSED / "meta.yaml"),
            "origin_xyz_m": brain["grid"]["origin_xyz_m"],
            "voxel_m": brain["grid"]["voxel_m"],
            "shape_zyx": brain["grid"]["shape_zyx"],
            "esdf": info(gb.PROCESSED / "esdf.npy", band_mm=2.0, outside_trunc_m=5e-4),
            "inside": info(gb.PROCESSED / "inside.npy"),
            "occupancy": info(gb.PROCESSED / "occupancy.npy"),
        },
        "centerline": {
            "graph": info(gb.PROCESSED / "centerline_graph.json",
                          n_points=5983, n_branches=157, units="m"),
            "vtp": info(gb.PROCESSED / "centerline.vtp"),
        },
        "sofa_scene": {
            "collision_mesh": info(gb.COLL_OBJ, units="mm", triangles=181848,
                                   decimation="quadric, keep 5%"),
            "visual_mesh": info(gb.VISU_OBJ, units="mm", triangles=36368,
                                role="VISUAL_ONLY_NEVER_COLLISION"),
            "branches": info(gb.BRANCHES_JSON, units="mm", n_branches=157),
            "loader": "repositories/stEVE_bench/eve_bench/cerebrovascular.py:149-168",
        },
        "reference_paths": {
            "production_manifest": info(stitched / "manifest.json", units="mm", n_entries=44),
            "loader_rule": "ReferencePathSet resolves <out>_smoothed.npy; raises if missing",
            "wire_only_train": info(ROOT / "endovascular/data/ica_paths/brain_wire_only_train/manifest.json"),
            "wire_only_val": info(ROOT / "endovascular/data/ica_paths/brain_wire_only_val/manifest.json"),
        },
        "code_entrypoints": [
            "endovascular/repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py",
            "endovascular/repositories/stEVE_bench/eve_bench/cerebrovascular.py",
            "endovascular/repositories/stEVE_bench/eve_bench/pathfinder.py",
            "endovascular/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py",
            "endovascular/convert_brain_scene.py",
        ],
        "baseline_config": {
            "source": "cerebrovascular.py __init__ defaults + launch_rl_train.sh",
            "dt_simulation_s": 0.003,
            "lmd_contact_mm": 0.15,
            "lmd_alarm_mm": 0.5,
            "lcp_build": False,
            "lcp_max_iterations": 3000,
            "friction": 0.1,
            "vessel_collision_both_side": False,
            "insertion_point_mm": [57.28, 86.30, 5.91],
            "insertion_direction": [-0.33, 0.41, 0.85],
            "guidewire": "Mirage 0.008in: tip Ø0.203 / proximal Ø0.305 mm, J-tip 2.0 mm/72deg",
            "catheter": "Marathon 1.5F: tip Ø0.50 / proximal Ø0.90 mm, J-tip 2.0 mm/72deg (engineering approximation)",
            "device_collision_model": "BeamAdapter default Point/Line; SphereCollisionModel is NOT in production",
            "production_path_manifest": "data/ica_paths/brain_stitched/manifest.json",
            "wire_only_manifests": [
                "data/ica_paths/brain_wire_only_train/manifest.json",
                "data/ica_paths/brain_wire_only_val/manifest.json",
            ],
        },
        "runtime_loading_verified": {
            "training": "MechanicalThrombectomy_train.py -> eve_bench.cerebrovascular.MechanicalThrombectomy",
            "eval": "evaluate_checkpoint.py / evaluate_official.py -> same class via agent factory",
            "diagnostics": "branch37_* run_case scripts import eve_bench.cerebrovascular; frozen_baseline.json records collision sha256 14de5d49...",
            "conclusion": "all production/eval/diagnostic entries load the same absolute mesh + branches.json",
        },
        "forbidden_loading_patterns": [
            "glob('*collision*.obj') / sorted(glob)[-1]",
            "searching by newest mtime",
            "falling back from *_smoothed.npy to raw .npy",
            "using cerebral_visual.obj as collision mesh",
            "loading data/ica_paths/brain/*.npy directly in training",
        ],
    }
    with open(TOP / "active_asset_manifest.json", "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)
    log("wrote active_asset_manifest.json")

    # ---- obsolete inventory
    obsolete = [e for e in entries if e["status"] in ("DEPRECATED", "ARCHIVED", "CANDIDATE")]
    with open(TOP / "obsolete_asset_inventory.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(entries[0].keys()))
        w.writeheader(); w.writerows(obsolete)
    log(f"wrote obsolete_asset_inventory.csv ({len(obsolete)} rows)")

    # ---- 一致性摘要
    bad = [e for e in entries if e["hash_match"] == "MISMATCH"]
    log(f"manifest hash mismatches: {len(bad)}")
    for e in bad:
        log(f"  MISMATCH {e['path']}")


if __name__ == "__main__":
    main()
