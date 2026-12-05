"""冻结物理基线核查（只读）。

核对本轮是否改变了历史成功长程实验的物理条件、资产与历史产物。
输出 FROZEN_BASELINE_CHECK.json。
"""
from __future__ import annotations

import hashlib
import json
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parents[1]

EXPECT = {
    "collision_mesh_faces": 181848,
    "collision_mesh_sha256": "14de5d49e13df1539feba9e489fa58426e689d4c5335e73d01f34db98eb985b7",
    "dt_simulation_s": 0.003,
    "contact_distance_mm": 0.02,
    "alarm_distance_mm": 0.5,
    "friction": 0.1,
    "lcp_build": False,
    "lcp_max_iterations": 3000,
    "lcp_tolerance": 1e-4,
    "lmd_angle_cone": 0.02,
    "guidewire_tip_outer_diameter_mm": 0.203,
    "catheter_tip_outer_diameter_mm": 0.50,
    "guidewire_collision_radius_mm": 0.1015,
    "catheter_collision_radius_mm": 0.25,
    "wire_tip_radius_mm": 1.0,
    "wire_tip_angle_deg": 72.0,
    "safety_tol_mm": -0.02,
    "action_duration_requested_s": 1.0 / 7.5,
    "n_substeps": 44,
    "action_duration_effective_s": 0.132,
}

ARTIFACTS = [
    "diagnostics/practical_long_range_navigation_v3/runs/D2_goal/run_nav.json",
    "diagnostics/practical_long_range_navigation_v3/runs/D2_goal/task_used.json",
    "diagnostics/long_range_dual_nav_v5/run_goal/run_nav.json",          # branch_131 成功
    "diagnostics/multi_path_long_range_validation_v1/runs/C_branch_75/run_nav.json",
    "diagnostics/multi_path_long_range_validation_v1/runs/regression_branch131/run_nav.json",
    "diagnostics/dual_device_bifurcation_mechanism_v3/runs/B_full_b137/run_nav.json",
    "diagnostics/dual_device_bifurcation_mechanism_v3/runs/A_shallow_exit_b137_v32/run_nav.json",
]


def sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def faces(p: Path) -> int:
    n = 0
    with open(p, encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("f "):
                n += 1
    return n


def main():
    import sys
    for p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
              ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))

    from research_config import resolve_research_config
    cfg = resolve_research_config()
    mesh = ROOT / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
    src = (ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env/"
           "sofabeamadapter_v33.py").read_text(encoding="utf-8")

    actual = {
        "collision_mesh_faces": faces(mesh),
        "collision_mesh_sha256": sha(mesh),
        "dt_simulation_s": cfg["physics"]["dt_simulation_s"],
        "contact_distance_mm": cfg["physics"]["contact_distance_mm"],
        "alarm_distance_mm": cfg["physics"]["alarm_distance_mm"],
        "friction": cfg["physics"]["friction"],
        "lcp_build": cfg["physics"]["lcp_build"],
        "lcp_max_iterations": cfg["physics"]["lcp_max_iterations"],
        "lcp_tolerance": float(re.search(r"tolerance=([0-9.eE+-]+)", src).group(1)),
        "lmd_angle_cone": float(re.search(r"angleCone=([0-9.eE+-]+)", src).group(1)),
        "guidewire_tip_outer_diameter_mm": cfg["devices"]["micro_guidewire"]["tip_outer_diameter_mm"],
        "catheter_tip_outer_diameter_mm": cfg["devices"]["micro_catheter"]["tip_outer_diameter_mm"],
        "guidewire_collision_radius_mm": round(
            cfg["devices"]["micro_guidewire"]["tip_outer_diameter_mm"] / 2.0, 6),
        "catheter_collision_radius_mm": round(
            cfg["devices"]["micro_catheter"]["tip_outer_diameter_mm"] / 2.0, 6),
        "wire_tip_radius_mm": cfg["devices"]["micro_guidewire"]["tip_radius_mm"],
        "wire_tip_angle_deg": cfg["devices"]["micro_guidewire"]["tip_angle_deg"],
        "safety_tol_mm": -float(cfg["safety"]["tol_mm"]),
        "action_duration_requested_s": cfg["action"]["duration_requested_s"],
        "n_substeps": cfg["action"]["n_substeps"],
        "action_duration_effective_s": cfg["action"]["duration_effective_s"],
    }
    checks = []
    for k, exp in EXPECT.items():
        got = actual[k]
        if isinstance(exp, float):
            ok = abs(float(got) - exp) <= max(1e-12, abs(exp) * 1e-9)
        else:
            ok = got == exp
        checks.append({"field": k, "expected": exp, "actual": got, "pass": bool(ok)})

    dirty = subprocess.run(["git", "diff", "--name-only"], cwd=ROOT,
                           stdout=subprocess.PIPE).stdout.decode().strip().splitlines()
    artifacts = []
    for rel in ARTIFACTS:
        p = ROOT / rel
        artifacts.append({
            "file": rel, "exists": p.exists(),
            "sha256": sha(p) if p.exists() else None,
            "modified_by_this_round": rel in dirty,
        })
    out = {
        "expected": EXPECT,
        "actual": actual,
        "checks": checks,
        "all_pass": all(c["pass"] for c in checks),
        "n_pass": sum(1 for c in checks if c["pass"]),
        "n_fail": sum(1 for c in checks if not c["pass"]),
        "historical_artifacts": artifacts,
        "dirty_files_this_round": dirty,
        "note": ("物理等价性=配置值/资产哈希一致；不表示已做真实物理重跑。"
                 "历史产物 modified_by_this_round 必须全部为 false。"),
    }
    (OUT / "FROZEN_BASELINE_CHECK.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({k: out[k] for k in ("n_pass", "n_fail", "all_pass")},
                     ensure_ascii=False))
    for c in checks:
        if not c["pass"]:
            print("[FAIL]", c)


if __name__ == "__main__":
    main()
