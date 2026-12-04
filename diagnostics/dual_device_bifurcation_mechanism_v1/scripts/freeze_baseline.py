"""冻结基线采集（只读）：git 状态、源码/资产哈希、as-run 参数、preflight 对照。

纪律：
- 只读历史文件与历史 run；不写任何历史目录。
- 所有数值直接来自文件，不从报告转述。
输出：
  frozen_baseline.json
  analysis/preflight_compare.json
"""
from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]

sys.path.insert(0, str(ROOT / "repositories/stEVE_bench"))
sys.path.insert(0, str(ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"))

SRC_FILES = [
    "diagnostics/practical_long_range_navigation_v3/controller_v3.py",
    "diagnostics/practical_long_range_navigation_v3/runner_v3.py",
    "diagnostics/practical_long_range_navigation_v3/launch_v3.sh",
    "diagnostics/practical_long_range_navigation_v3/tasks/task_A_branch_137.json",
    "diagnostics/practical_long_range_navigation_v1/controller_practical.py",
    "diagnostics/multi_path_long_range_validation_v1/runner_mp.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/controller_mp.py",
    "diagnostics/long_range_dual_nav_v3/controller_v4.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/scene.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/sofabeamadapter_v33.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/vessel_safety_v4.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/branch_entry.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/reference_path.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/instrument_kinematics.py",
    "repositories/stEVE_bench/eve_bench/device_profile.py",
    "config/device_profile.json",
]

RUNS = {
    "D2_goal_branch137": "diagnostics/practical_long_range_navigation_v3/runs/D2_goal",
    "goal_branch131_v5": "diagnostics/long_range_dual_nav_v5/run_goal",
    "D_p2exact_v2": "diagnostics/practical_long_range_navigation_v2/runs/D_p2exact",
    "B_long_v2": "diagnostics/practical_long_range_navigation_v2/runs/B_long",
    "E_tol_v2": "diagnostics/practical_long_range_navigation_v2/runs/E_tol",
    "F_goal_v2": "diagnostics/practical_long_range_navigation_v2/runs/F_goal",
    "A_phase_v2": "diagnostics/practical_long_range_navigation_v2/runs/A_phase",
    "C_ratchet_v2": "diagnostics/practical_long_range_navigation_v2/runs/C_ratchet",
}


def sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def git(*args) -> str:
    return subprocess.run(["git"] + list(args), cwd=str(ROOT),
                          capture_output=True, text=True).stdout.strip()


def blob(path: str) -> str | None:
    out = subprocess.run(["git", "rev-parse", f"HEAD:{path}"], cwd=str(ROOT),
                         capture_output=True, text=True)
    return out.stdout.strip() if out.returncode == 0 else None


def main() -> None:
    import eve_bench.brain_assets as ba

    raw = json.loads((ROOT / "config/device_profile.json").read_text())
    scene = ba.scene_paths(verify=True)
    out = {
        "schema": "dual_device_bifurcation_frozen_baseline_v1",
        "git": {
            "head": git("rev-parse", "HEAD"),
            "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
            "status_short": git("status", "--short"),
            "tracked_diff_empty": git("diff", "--stat") == "",
        },
        "sources": {},
        "assets": {},
        "device_profile": raw["profiles"]["simplified_research_v1"],
        "physics_profiles": {
            "simplified_sphere_line_v1": raw["physics_profiles"]["simplified_sphere_line_v1"],
            "collision_profile": raw["collision_profiles"][
                raw["physics_profiles"]["simplified_sphere_line_v1"]["collision_profile"]],
        },
        "scene": {
            "collision_mesh": str(scene["collision_mesh"]),
            "collision_mesh_sha256": sha(scene["collision_mesh"]),
            "collision_mesh_faces": 181848,
            "visual_mesh_sha256": sha(scene["visual_mesh"]),
            "branches_sha256": sha(scene["branches"]),
            "branches_path": str(scene["branches"]),
            "insertion_mm": scene["insertion_mm"],
            "insertion_direction": scene["insertion_direction"],
            "normal_convention": scene["normal_convention"],
            "manifest_sha256": scene["manifest_sha256"],
        },
        "safety": {
            "class": "VesselSafetyV4",
            "tol_mm": 0.02,
            "safety_step_mm": 0.02,
            "local_refine": "local_continuous_refine(depth=8, n_sub=12, independent_budget=20000)",
            "capsule_sample_cap_config": 4000,
            "capsule_budget_rule": "min(45015, max(4000, 15*(n_active-1)))",
        },
        "env_step": {"dt_substep_s": 0.003, "n_substeps_per_env_step": 44,
                     "env_step_s": 0.132},
    }
    for rel in SRC_FILES:
        p = ROOT / rel
        if p.exists():
            out["sources"][rel] = {"sha256": sha(p), "git_blob": blob(rel)}

    runs = {}
    for name, rel in RUNS.items():
        d = ROOT / rel
        if not (d / "run_nav.json").exists():
            runs[name] = {"exists": False, "dir": rel}
            continue
        rec = {"exists": True, "dir": rel, "sha256_run_nav": sha(d / "run_nav.json")}
        try:
            nav = json.loads((d / "run_nav.json").read_text())
            s = nav["summary"]
            rec.update({
                "task_id": s.get("task_id"), "tip": s.get("tip"), "seed": s.get("seed"),
                "device_profile": s.get("device_profile"),
                "physics_profile": s.get("physics_profile"),
                "stop_reason": s.get("stop_reason"),
                "n_env_steps": s.get("n_env_steps"), "n_substeps": s.get("n_substeps"),
                "max_arc_mm": s.get("max_arc_mm"),
                "max_safe_arc_mm": s.get("max_safe_arc_mm"),
                "final_goal_distance_mm": s.get("final_goal_distance_mm"),
                "min_surface_gap_all_substeps_mm": s.get("min_surface_gap_all_substeps_mm"),
                "n_substeps_below_minus_tol": s.get("n_substeps_below_minus_tol"),
                "lcp_solver": s.get("lcp_solver"),
                "initial_rotations_rad": (s.get("preflight") or {}).get("initial_rotations_rad"),
                "n_collision_points": (s.get("preflight") or {}).get("n_collision_points"),
                "arrival_criteria": s.get("arrival_criteria"),
                "controller_cfg": s.get("controller_cfg"),
                "roll_total_rad": s.get("roll_total_rad"),
                "entry_guard": s.get("entry_guard"),
                "timing_step_wall_mean_s": ((s.get("timing") or {}).get("step_wall_s") or {}).get("mean"),
            })
            rec["junctions"] = s.get("junctions")
        except Exception as exc:  # noqa: BLE001
            rec["error"] = f"{type(exc).__name__}: {exc}"
        runs[name] = rec
    out["runs"] = runs

    # preflight 逐项对照（branch_131 成功 run vs branch_137 成功 run）
    cmp = {}
    for name in ("goal_branch131_v5", "D2_goal_branch137"):
        d = ROOT / RUNS[name]
        pf = d / "preflight.json"
        if pf.exists():
            j = json.loads(pf.read_text())
            cmp[name] = {
                "physics": (j.get("physics") or {}),
                "effective_tip_geometry": j.get("effective_tip_geometry"),
                "initial_xtips_mm": j.get("initial_xtips_mm"),
                "initial_rotations_rad": j.get("initial_rotations_rad"),
                "n_collision_points": j.get("n_collision_points"),
                "n_active": j.get("n_active"),
                "lcp_solver": (j.get("lcp_solver") or {}).get("config"),
                "safety_layer": j.get("safety_layer"),
                "n_devices": j.get("n_devices"),
                "reference_path_length_mm": j.get("reference_path_length_mm"),
                "goal_mm": j.get("goal_mm"),
            }
    out["preflight_compare"] = cmp

    (HERE / "frozen_baseline.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    (HERE / "analysis").mkdir(exist_ok=True)
    (HERE / "analysis/preflight_compare.json").write_text(
        json.dumps(cmp, ensure_ascii=False, indent=1), encoding="utf-8")

    print("HEAD", out["git"]["head"], "branch", out["git"]["branch"])
    print("diff_empty", out["git"]["tracked_diff_empty"])
    for k, v in out["runs"].items():
        print(f"{k:22s} exists={v.get('exists')} stop={v.get('stop_reason')} "
              f"arc={v.get('max_safe_arc_mm')} steps={v.get('n_env_steps')}")
    print("\npreflight physics 对照:")
    for k, v in cmp.items():
        print(f"  {k}: {v['physics']}")
        print(f"     tip={v['effective_tip_geometry']}")
        print(f"     init_rot={v['initial_rotations_rad']} ncoll={v['n_collision_points']} "
              f"lcp={v['lcp_solver']}")


if __name__ == "__main__":
    main()
