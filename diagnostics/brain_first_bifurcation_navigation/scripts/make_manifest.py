"""生成 run_manifest.json：记录命令、配置 SHA、源码 SHA、结果文件 SHA。"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    files = []
    for sub in ("candidate_env", "src_snapshot", "config_snapshot",
                "tests", "scripts", "results", "logs"):
        d = ROOT / sub
        if not d.exists():
            continue
        for p in sorted(d.rglob("*")):
            if p.is_file() and p.stat().st_size < 200 * 1024 * 1024:
                files.append({"path": str(p.relative_to(ROOT)),
                              "size": p.stat().st_size,
                              "sha256": sha(p)})
    out = {
        "project": "endovascular",
        "round": "brain_first_bifurcation_navigation",
        "date": "2026-11-25",
        "environment": {
            "venv": "/data1/envs/rl_sim",
            "sofa": "sofa/SOFA_v23.06.00_Linux (shared, read-only)",
            "device_profile": "simplified_research_v1",
            "physics_profile": "simplified_sphere_line_v1",
            "threads": {"OMP": 1, "OPENBLAS": 1, "MKL": 1, "NUMEXPR": 1},
            "display": ":99",
        },
        "reference_path": "data/ica_paths/brain_ca_dfr/brain_branch_131_smoothed.npy",
        "target_branch": "brain_branch_155",
        "commands": [
            "python run_navigation.py --outdir ../results/main_R1R2 --seed 0 "
            "--max-env-steps 180 --max-wall-min 85",
            "python scripts/validate_assets.py",
            "python tests/test_minimal_fixes.py",
            "python profile_substep.py --steps 5 --outdir ../results",
            "python scripts/analyze_run.py --rundir results/main_R1R2 --outdir results",
        ],
        "files": files,
        "n_files": len(files),
    }
    (ROOT / "run_manifest.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print("files", len(files))


if __name__ == "__main__":
    main()
