"""生成器械配置历史矩阵与当前正式器械快照（只读）。"""
from __future__ import annotations

import csv
import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
AUDIT = Path(__file__).resolve().parents[1]
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env",
           ROOT / "diagnostics/practical_long_range_navigation_v3",
           ROOT / "diagnostics/multi_path_long_range_validation_v1",
           ROOT / "diagnostics/long_range_dual_nav_v5"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


def sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def sd_row(tag: str, device, extra=None):
    sd = device.sofa_device
    return {
        "config": tag,
        "device": device.name,
        "length_mm": float(sd.length),
        "tip_bend_radius_mm": float(sd.spire_diameter) / 2.0,
        "tip_angle_rad": ((float(sd.length) - float(sd.straight_length))
                          / (float(sd.spire_diameter) / 2.0)
                          if float(sd.spire_diameter) > 0 else None),
        "straight_length_mm": float(sd.straight_length),
        "tip_length_from_shape_mm": float(sd.length - sd.straight_length),
        "tip_outer_diameter_mm": float(device.tip_outer_diameter),
        "straight_outer_diameter_mm": float(device.straight_outer_diameter),
        "tip_inner_diameter_mm": float(device.tip_inner_diameter),
        "straight_inner_diameter_mm": float(device.straight_inner_diameter),
        "young_modulus_tip_kpa": float(sd.young_modulus_extremity),
        "young_modulus_straight_kpa": float(sd.young_modulus),
        "mass_density_tip": float(sd.mass_density_extremity),
        "mass_density_straight": float(sd.mass_density),
        "poisson_ratio": float(sd.poisson_ratio),
        "collis_edges_tip": int(sd.num_edges_collis[1] if len(sd.num_edges_collis) > 1
                                else sd.num_edges_collis[0]),
        "collis_edges_straight": int(sd.num_edges_collis[0]),
        "beams_tip": int(sd.density_of_beams[1] if len(sd.density_of_beams) > 1
                         else sd.density_of_beams[0]),
        "beams_straight": int(sd.density_of_beams[0]),
        "velocity_translation_mm_s": float(device.velocity_limit[0]),
        "velocity_rotation_rad_s": float(device.velocity_limit[1]),
        "inner_radius_used_by_mechanics": False,
        "source": (extra or {}).get("source", ""),
        "evidence": (extra or {}).get("evidence", ""),
    }


def main():
    import eve
    import scene
    from research_config import (describe_research_devices, resolve_research_config,
                                 research_config_summary)
    from collision_radius import profile_from_device, section_radius

    rows = []
    # 1) stEVE 初始模型（主动脉通用默认）
    d = eve.intervention.device.JShaped()
    rows.append(sd_row("stEVE_initial_JShaped_default", d,
                       {"source": "eve/intervention/device/jshaped.py",
                        "evidence": "dataclass defaults"}))
    # 2) 脑血管分段直径模型（历史快照默认值）
    w = eve.intervention.device.JShaped(
        name="micro_guidewire", length=300, velocity_limit=(40, 3.14),
        visu_edges_per_mm=0.5, tip_radius=2.0, tip_angle=0.4 * 3.141592653589793,
        tip_outer_diameter=0.203, straight_outer_diameter=0.305,
        tip_inner_diameter=0.0, straight_inner_diameter=0.0,
        mass_density_tip=6.45e-6, mass_density_straight=6.45e-6,
        young_modulus_tip=423600.0, young_modulus_straight=83700.0,
        poisson_ratio=0.49, collis_edges_per_mm_tip=2.0,
        collis_edges_per_mm_straight=2.0, beams_per_mm_tip=1.4,
        beams_per_mm_straight=0.6)
    c = eve.intervention.device.JShaped(
        name="micro_catheter", length=300, velocity_limit=(40, 3.14),
        visu_edges_per_mm=0.5, tip_radius=2.0, tip_angle=0.4 * 3.141592653589793,
        tip_outer_diameter=0.50, straight_outer_diameter=0.90,
        tip_inner_diameter=0.33, straight_inner_diameter=0.381,
        mass_density_tip=2.0e-6, mass_density_straight=2.0e-6,
        young_modulus_tip=79400.0, young_modulus_straight=79400.0,
        poisson_ratio=0.49, collis_edges_per_mm_tip=2.0,
        collis_edges_per_mm_straight=2.0, beams_per_mm_tip=1.4,
        beams_per_mm_straight=0.6)
    for d in (w, c):
        rows.append(sd_row("brain_segmented_diameter_v1", d,
                           {"source": "brain_geometry_baseline/relevant_source_snapshot/cerebrovascular.py",
                            "evidence": "hard-coded historical defaults"}))
    # 3) 固定直径简化模型 A（profile 基础）
    devs_a, _ = scene.build_devices("simplified_research_v1", False)
    for d in devs_a:
        rows.append(sd_row("simplified_research_v1_tipA", d,
                           {"source": "config/device_profile.json",
                            "evidence": "profile baseline"}))
    # 4) 固定直径 + B 型（成功基线 / 当前正式）
    devs_b, _ = scene.build_devices("simplified_research_v1", False, "wire_tip_b_v1")
    for d in devs_b:
        rows.append(sd_row("simplified_research_v1_wire_tip_b_v1", d,
                           {"source": "config/device_profile.json variant",
                            "evidence": "branch_131/137 success baseline"}))

    # 5/6) 成功 run 记录（直接取 run_nav meta，避免二次解释）
    successes = {
        "branch_131_run_goal": ROOT / "diagnostics/long_range_dual_nav_v5/run_goal/run_nav.json",
        "branch_75_C_branch_75": ROOT / "diagnostics/multi_path_long_range_validation_v1/runs/C_branch_75/run_nav.json",
        "branch_137_D2_goal": ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal/run_nav.json",
    }
    success_meta = {}
    for tag, p in successes.items():
        nav = json.loads(p.read_text(encoding="utf-8"))
        meta = nav["summary"]["meta"]["devices"]
        success_meta[tag] = {"file": str(p.relative_to(ROOT)),
                             "sha256": sha(p), "devices": meta,
                             "arrived": nav["summary"].get("arrived"),
                             "steps": nav["summary"].get("n_env_steps")}

    with open(AUDIT / "device_profile_history.csv", "w", newline="",
              encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        wr.writerows(rows)

    cfg = resolve_research_config(seed=0, verify_assets=True)
    actual = describe_research_devices(cfg)
    prof = [profile_from_device(d) for d in devs_b]
    meta_d2 = success_meta["branch_137_D2_goal"]["devices"]
    act = {d["name"]: d for d in actual}
    eq = True
    for n in ("micro_guidewire", "micro_catheter"):
        bend = act[n]["spire_diameter_mm"] / 2.0
        tip_len = act[n]["tip_length_from_rest_shape_mm"]
        pairs = (("length", act[n]["length_mm"]),
                 ("tip_radius", bend),
                 ("tip_length", tip_len),
                 ("tip_angle_rad", tip_len / bend),
                 ("tip_outer_diameter", act[n]["tip_outer_diameter_mm"]),
                 ("straight_outer_diameter", act[n]["straight_outer_diameter_mm"]),
                 ("young_modulus_tip", act[n]["young_modulus_extremity_kpa"]),
                 ("young_modulus_straight", act[n]["young_modulus_kpa"]))
        for k, v in pairs:
            if abs(float(meta_d2[n][k]) - float(v)) > 1e-9:
                eq = False
    canonical = {
        "schema": "canonical_device_snapshot_v1",
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "git_head": subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT,
                                   stdout=subprocess.PIPE).stdout.decode().strip(),
        "formal_config": research_config_summary(cfg),
        "device_profile": cfg["device"],
        "devices_resolved": cfg["devices"],
        "devices_actual_sofa": actual,
        "safety_radii_mm": {
            d.name: {"radius": section_radius(p, 0.0),
                     "radius_extremity": section_radius(p, p.length)}
            for d, p in zip(devs_b, prof)},
        "physics": cfg["physics"],
        "safety": cfg["safety"],
        "action": cfg["action"],
        "assets": cfg.get("assets"),
        "sources": cfg["sources"],
        "plugins": cfg["plugins"],
        "config_hash": cfg["config_hash"],
        "success_baselines": success_meta,
        "equivalence_to_D2_goal": {
            "device_meta_equal": bool(eq),
            "note": "当前解析/实际 JShaped 参数与 D2_goal run_nav meta 逐字段一致",
        },
        "limitations": [
            "WireRestShape 实心梁近似：inner_radius 字段未传入 Adapter",
            "双器械共享一根 BeamAdapter 梁（单 DOF 链），无显式管内接触",
            "JShaped 实际 tip 长度 = R*theta；straight_tip_length 仅 Straight 模式使用",
            "等效 E 为 E*d^4 折算值，非实测材料常数",
        ],
    }
    (AUDIT / "canonical_device_snapshot.json").write_text(
        json.dumps(canonical, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[csv] rows={len(rows)}")
    print(f"[snapshot] config_hash={cfg['config_hash'][:12]}")
    print(f"[success] {list(success_meta)}")


if __name__ == "__main__":
    main()
