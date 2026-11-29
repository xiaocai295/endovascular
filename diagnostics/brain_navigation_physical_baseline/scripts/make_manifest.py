"""生成 run_manifest.json（命令、环境、文件哈希、逐实验摘要）。"""
from __future__ import annotations

import hashlib
import json
import os
import platform
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
ENDO = BASE.parents[1]

COMMANDS = [
    "source /data1/wangtao/lerobot_training/endovascular/activate.sh",
    "cd diagnostics/brain_navigation_physical_baseline/candidate_env",
    "python run_baseline_case.py --case T1 --outdir ../results --seed 0",
    "python run_baseline_case.py --case T2 --outdir ../results --seed 0",
    "python run_baseline_case.py --case T3 --outdir ../results --seed 0",
    "python run_baseline_case.py --case T4 --outdir ../results --seed 0",
    "cd .. && python scripts/validate_reference_paths.py",
    "python scripts/analyze_baseline_results.py",
    "python tests/test_safety_hardening.py",
]


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def main():
    files = {}
    for p in sorted(BASE.rglob("*")):
        if p.is_file() and p.name != "run_manifest.json":
            files[str(p.relative_to(BASE))] = {
                "sha256": sha256(p), "size_bytes": p.stat().st_size}
    cases = {}
    for c in ("T1", "T2", "T3", "T4"):
        j = BASE / f"results/{c}.json"
        if not j.exists():
            continue
        s = json.loads(j.read_text(encoding="utf-8"))["summary"]
        cases[c] = {
            "n_env_steps": s["n_env_steps"],
            "n_substeps": s["n_substeps"],
            "safety_stopped": s["safety_stopped"],
            "min_surface_gap_mm": s["min_surface_gap_all_substeps"],
            "min_inactive_gap_mm": s["min_inactive_gap"],
            "run_wall_s": s["run_wall_s"],
            "mean_step_wall_s": s["step_wall_s"]["mean"],
            "n_collision_spheres": s["n_collision_spheres"],
            "dt_simulation_s": s["dt_simulation_s"],
        }
    summary = json.loads((BASE / "results/summary_metrics.json").read_text(encoding="utf-8"))
    manifest = {
        "generated": "2026-11-24",
        "project_root": str(ENDO),
        "evidence_dir": str(BASE),
        "python": sys.version.split()[0],
        "platform": platform.platform(),
        "sofa": str(ENDO / "sofa/SOFA_v23.06.00_Linux"),
        "sofa_version": "v23.06.00",
        "runtime": "/data1/envs/rl_sim",
        "thread_env": {"OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1",
                       "MKL_NUM_THREADS": "1", "NUMEXPR_NUM_THREADS": "1",
                       "DISPLAY": ":99"},
        "worker": "single process, single worker",
        "commands": COMMANDS,
        "config": {
            "device_profile": "simplified_research_v1",
            "physics_profile": "simplified_sphere_line_v1",
            "config_path": "endovascular/config/device_profile.json",
            "config_sha256": sha256(ENDO / "config/device_profile.json"),
        },
        "production_state": {
            "sofabeamadapter_sha256": sha256(
                ENDO / "repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py"),
            "production_physics_default": "production_point_line_v1 (point_line, 0.15 mm)",
            "switched": False,
            "deleted": False,
        },
        "cases": cases,
        "rotation_effect": summary.get("rotation_effect"),
        "repeatability_T1_T4": summary.get("repeatability_T1_T4"),
        "test_result": "tests/test_safety_hardening.py: 31 PASS",
        "files": files,
    }
    (BASE / "run_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"wrote run_manifest.json: {len(files)} files")


if __name__ == "__main__":
    main()
