"""生成本轮交付所需的清单/依赖证据。"""
from __future__ import annotations

import csv
import hashlib
import json
import sys
from pathlib import Path

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
OUT = ENDO / "diagnostics/brain_model_consolidation"
sys.path.insert(0, str(ENDO / "repositories/stEVE_bench"))

from eve_bench import brain_assets, device_profile  # noqa: E402
from eve_bench.pathfinder import ReferencePathSet  # noqa: E402


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 22), b""):
            h.update(c)
    return h.hexdigest()


def rel(p) -> str:
    return str(Path(p).resolve().relative_to(ENDO))


def main():
    # ---------------- local_asset_manifest
    m = json.load(open(ENDO / "data/brain/asset_manifest.json"))
    local = {
        "schema_version": "local_asset_manifest_v1",
        "note": "endovascular 内部唯一生产资产清单；由 data/brain/asset_manifest.json 派生并补充参考路径配置。",
        "assets": m["assets"],
        "scene": m["scene"],
        "reference_path_profiles": {
            "production": {
                "manifest": "data/ica_paths/brain_stitched/manifest.json",
                "path_kind": "centerline_stitched_unsmoothed",
                "ca_dfr_optimized": False,
                "units": "mm",
                "sha256": sha256(ENDO / "data/ica_paths/brain_stitched/manifest.json"),
                "role": "production benchmark (44 paths, curvature-validated baseline)",
            },
            "wire_only_train": {
                "manifest": "data/ica_paths/brain_wire_only_train/manifest.json",
                "sha256": sha256(ENDO / "data/ica_paths/brain_wire_only_train/manifest.json"),
            },
            "wire_only_val": {
                "manifest": "data/ica_paths/brain_wire_only_val/manifest.json",
                "sha256": sha256(ENDO / "data/ica_paths/brain_wire_only_val/manifest.json"),
            },
            "ca_dfr_validated": {
                "manifest": "data/ica_paths/brain_ca_dfr/manifest.json",
                "path_kind": "ltto_ca_dfr_smoothed",
                "ca_dfr_optimized": True,
                "units": "m",
                "n_paths": 26,
                "sha256": sha256(ENDO / "data/ica_paths/brain_ca_dfr/manifest.json"),
                "role": "validated CA-DFR optimized subset; comparison only, not mixed with production",
            },
        },
        "device_config": device_profile.profile_summary(),
        "forbidden_loading_patterns": m["forbidden_patterns"],
    }
    with open(OUT / "local_asset_manifest.json", "w", encoding="utf-8") as f:
        json.dump(local, f, indent=2, ensure_ascii=False)

    # ---------------- runtime dependency check
    from eve_bench import MechanicalThrombectomy
    checks = {}
    for name, prof in (("production", "production_point_line_v1"),
                       ("candidate", "candidate_sphere_line_v1")):
        env = MechanicalThrombectomy(
            reference_path_manifest="data/ica_paths/brain_stitched/manifest.json",
            path_split="train", physics_profile=prof)
        src_mesh = Path(env.vessel_tree.mesh)
        temp_mesh = Path(env.vessel_tree.mesh_path)
        checks[name] = {
            "physics_profile": prof,
            "device_profile": env.device_profile,
            "collision_model": env.collision_model,
            "contact_distance_mm": env.contact_distance_mm,
            "lmd_alarm_mm": env.target.__class__.__name__ and None,
            "dt_simulation": env.dt_simulation,
            "lcp_build": env.lcp_build,
            "lcp_max_iterations": env.lcp_max_iterations,
            "friction": env.friction,
            "asset_manifest": env.brain_asset_manifest,
            "asset_manifest_sha256": env.brain_asset_manifest_sha256,
            "collision_mesh_source": str(src_mesh.resolve()),
            "collision_mesh_source_sha256": sha256(src_mesh),
            "collision_mesh_temp_copy": str(temp_mesh),
            "collision_mesh_temp_sha256": sha256(temp_mesh),
            "visual_mesh_source": str(env.vessel_tree.visu_mesh),
            "branches_source": rel(ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"),
            "target_manifest": env.target.manifest_file,
            "target_path_kind": env.target.path_kind,
            "target_units": env.target.path_unit,
            "target_n_paths": env.target.n_paths,
            "target_first_entry_file": env.target.entries[0]["out"],
            "all_paths_inside_endovascular": all(
                ENDO in (ENDO / e["out"]).resolve().parents for e in env.target.entries),
        }
        # 补上 alarm（从 physics profile 读取）
        phy = device_profile.load_physics_profile(prof)
        checks[name]["lmd_alarm_mm"] = phy["alarm_distance_mm"]
        checks[name]["config_profile_sha256"] = device_profile.profile_summary()["sha256"]

    forbidden = []
    src_text = "\n".join(
        (ENDO / p).read_text(encoding="utf-8")
        for p in ("repositories/stEVE_bench/eve_bench/cerebrovascular.py",
                  "repositories/stEVE_bench/eve_bench/pathfinder.py",
                  "repositories/stEVE_bench/eve_bench/brain_assets.py",
                  "convert_brain_scene.py")
    )
    for pat in ("/data1/wangtao/lerobot_training/vascular_navigation",
                "vascular_navigation/data", "sorted(glob", "glob.glob", "glob(",
                "os.listdir", "_smoothed.npy", "DATA_DIR"):
        if pat in src_text:
            forbidden.append(pat)
    checks["forbidden_patterns_found"] = forbidden
    checks["all_resolved_under_endovascular"] = all(
        checks[k]["all_paths_inside_endovascular"] for k in ("production", "candidate"))
    with open(OUT / "runtime_dependency_check.json", "w", encoding="utf-8") as f:
        json.dump(checks, f, indent=2, ensure_ascii=False)

    # ---------------- device parameter source matrix
    raw = json.load(open(ENDO / "config/device_profile.json"))
    rows = []
    for dev_name, dev in raw["profiles"]["mirage_marathon_v1"]["devices"].items():
        for section, cls in (("manufacturer_nominal", "manufacturer_nominal"),
                             ("equivalent_mechanics", "equivalent_mechanics_uncalibrated"),
                             ("simulation_geometry", "natural_shape_engineering_assumption"),
                             ("numerical", "numerical_solver")):
            for k, v in dev[section].items():
                if isinstance(v, (int, float, str, bool)):
                    rows.append({
                        "item": f"{dev_name}.{k}", "value": v, "class": cls,
                        "source": "config/device_profile.json",
                        "status": dev[section].get("status", "") if isinstance(dev[section], dict) else "",
                        "note": dev[section].get("note", "") if isinstance(dev[section], dict) else "",
                    })
    for cname, c in raw["collision_profiles"].items():
        for k, v in c.items():
            rows.append({"item": f"collision.{cname}.{k}", "value": v, "class": "collision_model",
                         "source": "config/device_profile.json", "status": c.get("status", ""),
                         "note": c.get("note", "")})
    for pname, p in raw["physics_profiles"].items():
        for k, v in p.items():
            rows.append({"item": f"physics.{pname}.{k}", "value": v, "class": "physics_profile",
                         "source": "config/device_profile.json", "status": p.get("status", ""),
                         "note": p.get("note", "")})
    rows.append({"item": "solver.lcp_tolerance", "value": 1e-4, "class": "numerical_solver",
                 "source": "repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py:288",
                 "status": "hardcoded_unchanged", "note": "本轮不改求解器常量"})
    with open(OUT / "device_parameter_source_matrix.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["item", "value", "class", "source", "status", "note"])
        w.writeheader()
        w.writerows(rows)

    # ---------------- retained assets
    retained = [
        ("data/brain/raw/brain_vascular.stl", "RAW", "原始几何，唯一真值"),
        ("data/brain/processed/meta.yaml", "ACTIVE", "栅格参数"),
        ("data/brain/processed/inside.npy", "ACTIVE", "内腔体素"),
        ("data/brain/processed/occupancy.npy", "ACTIVE", "壁壳体素"),
        ("data/brain/processed/esdf.npy", "ACTIVE", "BAND-ESDF"),
        ("data/brain/processed/centerline.vtp", "ACTIVE", "中心线"),
        ("data/brain/processed/centerline_m.npy", "ACTIVE", "中心线点"),
        ("data/brain/processed/centerline_m_feats.npy", "ACTIVE", "中心线特征"),
        ("data/brain/processed/centerline_graph.json", "ACTIVE", "拓扑图"),
        ("data/brain/processed/obstacles.yaml", "ACTIVE", "虚拟障碍"),
        ("data/brain/asset_manifest.json", "ACTIVE", "唯一生产资产入口"),
        ("repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj", "ACTIVE_COLLISION", "当前碰撞几何基线"),
        ("repositories/stEVE_bench/data/cerebrovascular/cerebral_visual.obj", "ACTIVE_VISUAL_ONLY", "仅渲染"),
        ("repositories/stEVE_bench/data/cerebrovascular/branches.json", "ACTIVE", "SOFA 分支"),
        ("data/ica_paths/brain_stitched/manifest.json", "ACTIVE", "生产参考路径 manifest"),
        ("data/ica_paths/brain_wire_only_train/manifest.json", "ACTIVE", "wire-only 训练集"),
        ("data/ica_paths/brain_wire_only_val/manifest.json", "ACTIVE", "wire-only 验证集"),
        ("data/ica_paths/brain_ca_dfr/manifest.json", "ACTIVE_COMPARISON", "26 条已验证 CA-DFR 优化路径"),
        ("data/ica_paths/brain", "DEPRECATED", "旧 CA-DFR 混合目录（未删，训练禁用）"),
        ("data/ica_paths/brain_feasible/manifest.json", "ARCHIVED", "2 条后处理可行路径"),
        ("config/device_profile.json", "ACTIVE", "唯一器械/物理配置"),
        ("repositories/stEVE_bench/eve_bench/brain_assets.py", "ACTIVE", "资产 manifest 加载器"),
        ("repositories/stEVE_bench/eve_bench/device_profile.py", "ACTIVE", "器械配置加载器"),
        ("diagnostics/device_collision_resolution_v1/final_report.md", "EVIDENCE", "v1 失败证据"),
        ("diagnostics/device_collision_resolution_v2/final_report.md", "EVIDENCE", "v2 失败证据"),
        ("diagnostics/device_collision_resolution_v3/final_report.md", "EVIDENCE", "v3 候选证据"),
        ("diagnostics/device_collision_resolution_v3/cpp", "CANDIDATE", "v3 C++ 半径映射"),
        ("diagnostics/brain_geometry_baseline/final_report.md", "EVIDENCE", "几何基线（含 ERRATA）"),
    ]
    with open(OUT / "retained_assets_manifest.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["path", "status", "reason", "sha256"])
        for p, st, why in retained:
            full = ENDO / p
            w.writerow([p, st, why, sha256(full) if full.is_file() else ""])

    print("wrote deliverables")


if __name__ == "__main__":
    main()
