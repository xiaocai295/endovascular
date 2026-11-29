"""双器械短程真实场景验证（v3.3 尖端重建 + V2 安全检查）。

目的：在真实脑血管入口、冻结配置下，验证
1. 导丝领先导管时导管尖端不再 NaN（材料坐标 + BeamInterpolation 复算）；
2. 材料伸出量、两尖端真实空间距离、各自路径进度可分别记录；
3. 相对插入、保持、回撤过程安全（连续实体间隙 ≥ −0.02 mm）；
4. 零输入响应（保持阶段尖端仍在运动，不假设立即静止）。

用法：python run_dual.py --outdir ../results/dual --seed 0 --steps 12
"""
from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")

import numpy as np

from scene import build_scene
from reference_path import PathTracker, load_path

DURATION = 1.0 / 7.5

PHASES = [
    ("catheter_in", [[0.0, 0.0], [8.0, 0.0]], 4),
    ("wire_out", [[8.0, 0.0], [0.0, 0.0]], 6),
    ("hold_1", [[0.0, 0.0], [0.0, 0.0]], 2),
    ("wire_retract", [[-4.0, 0.0], [0.0, 0.0]], 2),
    ("catheter_advance", [[0.0, 0.0], [3.0, 0.0]], 2),
    ("hold_2", [[0.0, 0.0], [0.0, 0.0]], 1),
]


def _j(x):
    if isinstance(x, dict):
        return {k: _j(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_j(v) for v in x]
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    return x


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--outdir", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--limit", type=int, default=0)
    args = ap.parse_args()
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)

    t0 = time.time()
    built = build_scene("simplified_research_v1", "simplified_sphere_line_v1",
                        wire_only=False, seed=args.seed)
    build_s = time.time() - t0
    sim = built.sim
    ref = load_path("brain_branch_131")
    trackers = [PathTracker(ref, window_mm=6.0), PathTracker(ref, window_mm=6.0)]
    for t in trackers:
        t.reset(0)

    recs = []
    trace = []
    t_run = time.time()
    n_done = 0
    stop_reason = None
    error = None
    try:
        tips = sim.instrument_tips()
        recs.append({"phase": "initial", "tips": tips,
                     "xtips": list(map(float, sim._inserted_lengths)),
                     "rotations": list(map(float, sim._rotations)),
                     "wall_s": 0.0})
        for tag, rows, n in PHASES:
            act = np.asarray(rows, float)
            for k in range(n):
                if args.limit and n_done >= args.limit:
                    stop_reason = "limit"
                    break
                t = time.time()
                sim.step(act.copy(), DURATION)
                wall = time.time() - t
                n_done += 1
                tips = sim.instrument_tips()
                projs = [tr.project(np.asarray(t["tip_pos_mm"], float))
                         for tr, t in zip(trackers, tips)]
                info = sim._safety_trace[-1] if sim._safety_trace else {}
                trace.extend(sim._safety_trace[len(trace):])
                recs.append({
                    "phase": tag, "phase_step": k,
                    "actions": act.reshape(-1).tolist(),
                    "xtips": list(map(float, sim._inserted_lengths)),
                    "rotations": list(map(float, sim._rotations)),
                    "tips": tips,
                    "arc_mm": [p["arc_mm"] for p in projs],
                    "lateral_mm": [p["lateral_mm"] for p in projs],
                    "min_surface_gap": info.get("min_surface_gap"),
                    "capsule_min_gap": (info.get("capsule_check") or {}).get("min_gap"),
                    "n_active": info.get("n_active"),
                    "n_ambiguous": info.get("n_ambiguous"),
                    "wall_s": wall,
                })
                print(f"[{tag} {k}] xtips={np.round(sim._inserted_lengths, 2).tolist()} "
                      f"tips={[np.round(t['tip_pos_mm'], 2).tolist() for t in tips]} "
                      f"protrusion={tips[0].get('material_protrusion_vs_1_mm')} "
                      f"dist={tips[0].get('tip_spatial_distance_mm')} "
                      f"arc={[round(p['arc_mm'], 2) for p in projs]} "
                      f"gap={info.get('min_surface_gap')} wall={wall:.1f}s", flush=True)
                if sim._safety_stopped:
                    stop_reason = "safety_latch"
                    break
            if stop_reason:
                break
    except Exception as exc:
        error = f"{type(exc).__name__}: {exc}"
        stop_reason = "exception"

    trace.extend(sim._safety_trace[len(trace):])
    gaps = [t.get("min_surface_gap") for t in trace
            if isinstance(t.get("min_surface_gap"), (int, float))]
    gaps = [float(g) for g in gaps if np.isfinite(g)]
    caps = [(t.get("capsule_check") or {}).get("min_gap") for t in trace]
    caps = [float(g) for g in caps if isinstance(g, (int, float)) and np.isfinite(g)]
    summary = {
        "case": "dual_short",
        "seed": args.seed,
        "n_env_steps": n_done,
        "n_substeps": len(trace),
        "stop_reason": stop_reason,
        "error": error,
        "safety_stopped": bool(sim._safety_stopped),
        "safety_info": _j(sim._safety_info),
        "n_devices": 2,
        "min_surface_gap_all_substeps_mm": min(gaps) if gaps else None,
        "min_capsule_gap_all_substeps_mm": min(caps) if caps else None,
        "n_substeps_below_minus_tol": int(sum(g < -0.02 for g in gaps)),
        "nan_or_missing_tips": any(
            any(not np.all(np.isfinite(t["tip_pos_mm"])) for t in r["tips"])
            for r in recs),
        "max_tip_distance_mm": max(
            [t.get("tip_spatial_distance_mm", 0.0) for r in recs for t in r["tips"]]),
        "max_material_protrusion_mm": max(
            [t.get("material_protrusion_vs_1_mm", 0.0) for r in recs for t in r["tips"]]),
        "build_s": build_s,
        "run_s": time.time() - t_run,
        "sim_internal": _j(sim.timing),
        "meta": _j(built.meta),
    }
    (outdir / "run_dual.json").write_text(
        json.dumps(_j({"summary": summary, "records": recs, "safety_trace": trace}),
                   ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({k: summary[k] for k in (
        "n_env_steps", "n_substeps", "stop_reason", "min_surface_gap_all_substeps_mm",
        "min_capsule_gap_all_substeps_mm", "nan_or_missing_tips",
        "max_tip_distance_mm", "max_material_protrusion_mm")}, ensure_ascii=False))
    try:
        sim.close()
    except Exception:
        pass


if __name__ == "__main__":
    main()
