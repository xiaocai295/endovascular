"""候选物理基线场景构造（不修改生产代码）。

与上一轮 `brain_navigation_physical_baseline/candidate_env/scene.py` 的差异：
1. 适配器换成 v3.3（尖端材料坐标重建 + 重置解锁修复）；
2. 安全函数换成 VesselSafetyV2（离散球 + 连续梁包络 + 显式不可判定失败）。
其余几何、器械、物理参数完全一致（simplified_research_v1 /
simplified_sphere_line_v1 / 181848 面脑血管碰撞网格 / 0.203 & 0.50 mm）。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

_HERE = Path(__file__).resolve().parent
_ENDO = _HERE.parents[2]
for _p in (_ENDO / "repositories/stEVE", _ENDO / "repositories/stEVE_bench", _HERE):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from eve.intervention.device import JShaped  # noqa: E402
from eve.intervention.vesseltree import FromMesh  # noqa: E402
from eve.intervention.vesseltree.util.branch import BranchWithRadii  # noqa: E402
from eve_bench.brain_assets import scene_paths  # noqa: E402
from eve_bench.device_profile import (  # noqa: E402
    load_physics_profile,
    profile_summary,
    resolve_devices,
    validate_pairing,
)

from sofabeamadapter_v33 import SofaBeamAdapter  # noqa: E402
from vessel_safety_v2 import VesselSafetyV2  # noqa: E402


def _load_branches(path) -> list:
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    return [
        BranchWithRadii(
            name=b["name"],
            coordinates=np.array(b["coordinates"], dtype=np.float32),
            radii=np.array(b["radii"], dtype=np.float32),
        )
        for b in data["branches"]
    ]


def build_device(name: str, d: dict, color) -> JShaped:
    """按 resolve_devices() 的扁平参数构造 JShaped，与生产字段一一对应。"""
    return JShaped(
        name=name,
        length=d["length"],
        velocity_limit=tuple(d["velocity_limit"]),
        visu_edges_per_mm=0.5,
        tip_radius=d["tip_radius"],
        tip_angle=d["tip_angle_rad"],
        tip_outer_diameter=d["tip_outer_diameter"],
        straight_outer_diameter=d["straight_outer_diameter"],
        tip_inner_diameter=d["tip_inner_diameter"],
        straight_inner_diameter=d["straight_inner_diameter"],
        poisson_ratio=d["poisson_ratio"],
        young_modulus_tip=d["young_modulus_tip"],
        young_modulus_straight=d["young_modulus_straight"],
        mass_density_tip=d["mass_density_tip"],
        mass_density_straight=d["mass_density_straight"],
        collis_edges_per_mm_tip=d["collis_edges_per_mm_tip"],
        collis_edges_per_mm_straight=d["collis_edges_per_mm_straight"],
        beams_per_mm_tip=d["beams_per_mm_tip"],
        beams_per_mm_straight=d["beams_per_mm_straight"],
        color=color,
    )


def build_devices(device_profile: str, wire_only: bool, device_variant=None):
    dev = resolve_devices(device_profile, device_variant)
    gw = dev["micro_guidewire"]
    ct = dev["micro_catheter"]
    devices = [build_device("micro_guidewire", gw, (0.0, 0.0, 1.0))]
    if not wire_only:
        devices.append(build_device("micro_catheter", ct, (1.0, 0.0, 0.0)))
    return devices, dev


def build_scene(device_profile: str, physics_profile: str, wire_only: bool,
                seed: int, tol_mm: float = 0.02,
                require_curve_bound: bool = True,
                safety_step_mm: float = 0.04,
                device_variant=None, safety_cls=None):
    scene = scene_paths(verify=True)
    phy = load_physics_profile(physics_profile)
    if phy["collision_model"] != "sphere_line":
        raise RuntimeError(
            f"候选基线只允许 sphere_line，实际 {phy['collision_model']}"
        )
    if abs(phy["contact_distance_mm"] - 0.02) > 1e-12:
        raise RuntimeError("候选基线 contactDistance 必须为 0.02 mm")
    # 器械离散密度必须支撑连续球包络（否则球间存在空洞，器械可穿壁）
    validate_pairing(device_profile, physics_profile, device_variant)

    devices, dev = build_devices(device_profile, wire_only, device_variant)
    branches = _load_branches(scene["branches"])
    vessel_tree = FromMesh(
        str(scene["collision_mesh"]),
        list(scene["insertion_mm"]),
        list(scene["insertion_direction"]),
        branch_list=branches,
        rotation_yzx_deg=[0.0, 0.0, 0.0],
        scaling_xyz=[1.0, 1.0, 1.0],
        rotate_branches=False,
        rotate_ip=False,
        visu_mesh=str(scene["visual_mesh"]),
    )

    # 显式安全后端：默认保持历史行为（VesselSafetyV2），新研究入口必须显式传入
    # VesselSafetyV4，不再依赖 runner 对 scene.VesselSafetyV2 的 monkey patch。
    cls = safety_cls or VesselSafetyV2
    safety = cls(scene["collision_mesh"], tol=tol_mm,
                 require_curve_bound=require_curve_bound,
                 step_mm=safety_step_mm)
    sim = SofaBeamAdapter(
        friction=float(phy["friction"]),
        dt_simulation=float(phy["dt_simulation_s"]),
        lmd_contact=float(phy["contact_distance_mm"]),
        lmd_alarm=float(phy["alarm_distance_mm"]),
        lcp_build=bool(phy["lcp_build"]),
        lcp_max_iterations=int(phy["lcp_max_iterations"]),
        vessel_both_side=bool(phy["vessel_both_side"]),
        safety_fn=safety,
        safety_tol=tol_mm,
        record_substeps=True,
    )
    sim.reset(
        insertion_point=vessel_tree.insertion.position,
        insertion_direction=vessel_tree.insertion.direction,
        mesh_path=vessel_tree.mesh_path,
        devices=devices,
        coords_low=vessel_tree.coordinate_space.low,
        coords_high=vessel_tree.coordinate_space.high,
        vessel_visual_path=vessel_tree.visu_mesh_path,
        seed=seed,
    )
    meta = {
        "device_profile": device_profile,
        "device_variant": device_variant,
        "physics_profile": physics_profile,
        "safety_backend": {
            "class": cls.__name__,
            "module": cls.__module__,
            "explicit": safety_cls is not None,
        },
        "physics": {k: phy[k] for k in (
            "collision_model", "contact_distance_mm", "alarm_distance_mm",
            "dt_simulation_s", "friction", "lcp_build", "lcp_max_iterations",
            "vessel_both_side")},
        "devices": {
            k: {kk: v[kk] for kk in (
                "model", "length", "tip_length", "tip_radius", "tip_angle_rad",
                "straight_tip_length", "tip_outer_diameter", "straight_outer_diameter",
                "tip_inner_diameter", "straight_inner_diameter",
                "young_modulus_tip", "young_modulus_straight",
                "collis_edges_per_mm_tip", "collis_edges_per_mm_straight",
                "beams_per_mm_tip", "beams_per_mm_straight")}
            for k, v in dev.items()
        },
        "assets": {
            "collision_mesh": str(scene["collision_mesh"]),
            "visual_mesh": str(scene["visual_mesh"]),
            "branches": str(scene["branches"]),
            "manifest": str(scene["manifest_path"]),
            "manifest_sha256": str(scene["manifest_sha256"]),
            "insertion_mm": list(map(float, scene["insertion_mm"])),
            "insertion_direction": list(map(float, scene["insertion_direction"])),
            "normal_convention": scene["normal_convention"],
            "collision_mesh_faces": int(safety.n_faces),
        },
        "profile_summary": profile_summary(),
        "wire_only": bool(wire_only),
        "seed": int(seed),
        "safety_tol_mm": float(tol_mm),
        "safety_step_mm": float(safety_step_mm),
        "initial_safety": sim._initial_safety_info,
        "num_collision_spheres": int(sim._num_collis_points),
        "radius_profiles": [
            {"name": p.name, "length": p.length, "straight_length": p.straight_length,
             "radius": p.radius, "radius_extremity": p.radius_extremity,
             "key_points": list(p.key_points),
             "num_edges_collis": list(p.num_edges_collis)}
            for p in sim._radius_profiles
        ],
    }
    return SimpleNamespace(sim=sim, safety=safety, devices=devices,
                           vessel_tree=vessel_tree, scene=scene, meta=meta)
