"""性能剖析（复用上一轮 profile_substep.py 的最小版本）。

在真实脑血管入口、冻结配置下跑少量子步，分离：
- SOFA animate（含 MultiAdaptiveBeamMapping、碰撞检测、LCP 求解）
- Python 碰撞点分布重建
- VesselSafetyV2 安全检查（球 / 连续梁 / 非活动球）
- 器械尖端 BeamInterpolation 复算

用法：python profile_substep.py --steps 5 --outdir ../results
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scene import build_scene  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=5)
    ap.add_argument("--velocity", type=float, default=8.0)
    ap.add_argument("--outdir", default="../results")
    args = ap.parse_args()

    t0 = time.time()
    b = build_scene("simplified_research_v1", "simplified_sphere_line_v1", True, seed=0)
    build_s = time.time() - t0
    sim = b.sim
    rows = []
    for k in range(args.steps):
        t = time.time()
        sim._instruments_combined.m_ircontroller.xtip = [
            float(sim._instruments_combined.m_ircontroller.xtip.value[0])
            + args.velocity * sim.dt_simulation]
        t_dist = time.time() - t
        t = time.time(); sim._compute_python_distribution(); t_dist = time.time() - t
        t = time.time(); sim._sofa.Simulation.animate(sim.root, sim.dt_simulation); t_anim = time.time() - t
        t = time.time(); sim._after_substep(); t_after = time.time() - t
        tips = sim._last_tip_states
        row = {
            "substep": k,
            "animate_s": t_anim,
            "python_distribution_s": t_dist,
            "after_substep_s": t_after,
            "safety_s": float(sim.timing["safety_s"]) if k == 0 else None,
            "xtip_mm": float(sim._inserted_lengths[0]),
            "n_active": int((sim._mapping_snapshots[-1]["mapping"]["activated"]).sum()),
            "min_surface_gap": sim._safety_trace[-1].get("min_surface_gap"),
            "capsule_min_gap": (sim._safety_trace[-1].get("capsule_check") or {}).get("min_gap"),
            "contacts": int(sim._contact_listener.getNumberOfContacts()),
            "line_contacts": int(sim._line_contact_listener.getNumberOfContacts()),
            "tip_pos_mm": None if not tips else tips[0]["tip_pos_mm"],
        }
        rows.append(row)
        print(json.dumps(row, ensure_ascii=False), flush=True)

    out = {
        "build_s": build_s,
        "n_substeps": args.steps,
        "environment": {
            "device_profile": "simplified_research_v1",
            "physics_profile": "simplified_sphere_line_v1",
            "collision_mesh_faces": b.meta["assets"]["collision_mesh_faces"],
            "n_collision_spheres": b.meta["num_collision_spheres"],
        },
        "sim_internal_timing": sim.timing,
        "rows": rows,
        "note": (
            "SOFA animate 包含 MultiAdaptiveBeamMapping（逐点 getBeamAtCurvAbs）、"
            "碰撞检测与 LCP 约束求解；上一轮通道消融已证明 mapping 为主要成本。"
            "本轮新增安全层（球+连续梁+非活动球）单独计时。"),
    }
    Path(args.outdir).mkdir(parents=True, exist_ok=True)
    (Path(args.outdir) / "profile_substep.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    try:
        sim.close()
    except Exception:
        pass


if __name__ == "__main__":
    main()
