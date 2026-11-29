#!/usr/bin/env python
"""冻结本轮基线：代码/物理配置/网格/路径的 SHA256。只读。"""
from __future__ import annotations

import hashlib
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    files = {
        "baseline_run_case.py": os.path.join(HERE, "baseline_code", "run_case.py"),
        "baseline_diag_lib.py": os.path.join(HERE, "baseline_code", "diag_lib.py"),
        "baseline_monoplanestatic.py": os.path.join(HERE, "baseline_code", "monoplanestatic.py"),
        "baseline_simulationmp.py": os.path.join(HERE, "baseline_code", "simulationmp.py"),
        "baseline_sofabeamadapter.py": os.path.join(HERE, "baseline_code", "sofabeamadapter.py"),
        "baseline_cerebrovascular.py": os.path.join(HERE, "baseline_code", "cerebrovascular.py"),
        "baseline_config_frozen.json": os.path.join(HERE, "baseline_code", "config_frozen.json"),
        "collision_mesh": os.path.join(ROOT, "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"),
        "branches_json": os.path.join(ROOT, "repositories/stEVE_bench/data/cerebrovascular/branches.json"),
        "reference_path": os.path.join(ROOT, "data/ica_paths/brain_stitched/brain_branch_37_smoothed.npy"),
    }
    out = {
        "date": "2026-11-22",
        "note": "本轮只改第二段滚转时机；基线代码与物理配置在此冻结，不再修改。",
        "files": {k: {"path": v, "sha256": sha(v)} for k, v in files.items()},
        "frozen_physics": json.load(open(os.path.join(HERE, "baseline_code", "config_frozen.json"), encoding="utf-8")),
    }
    with open(os.path.join(HERE, "frozen_baseline.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print(json.dumps({k: v["sha256"][:16] for k, v in out["files"].items()},
                     ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
