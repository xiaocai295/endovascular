"""梁场景 constraintForces 探针：验证可读性、每接触约束数、量纲与监测中立性。

用法：
  python probe_beam_forces.py --cf 1 --steps 14 --tag cf_on
  python probe_beam_forces.py --cf 0 --steps 14 --tag cf_off
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

os.environ.setdefault("DISPLAY", ":99")
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(k, "1")

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent
sys.path.insert(0, str(ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"))

DT_ENV = 1.0 / 7.5


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cf", type=int, default=1, choices=(0, 1))
    ap.add_argument("--steps", type=int, default=14)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--tag", default="")
    ap.add_argument("--v", type=float, default=10.0)
    ap.add_argument("--outdir", default=str(OUT / "results"))
    args = ap.parse_args()

    from scene import build_scene

    t0 = time.time()
    sc = build_scene("simplified_research_v1", "simplified_sphere_line_v1", True,
                     seed=args.seed, tol_mm=0.02)
    sim = sc.sim
    lcp = next(o for o in sim.root.objects if "LCP" in o.getClassName())
    build_s = time.time() - t0
    lcp.computeConstraintForces.value = bool(args.cf)
    print(f"[BUILD] {build_s:.1f}s cf={lcp.computeConstraintForces.value} "
          f"ncoll={sc.meta['num_collision_spheres']}", flush=True)

    recs = []
    for i in range(args.steps):
        t = time.time()
        sim.step(np.array([[args.v, 0.0]]), DT_ENV)
        wall = time.time() - t
        cf = np.asarray(lcp.constraintForces.value, float).reshape(-1)
        npts = len(sim._contact_listener.getContactPoints() or [])
        try:
            elems = sim._contact_listener.getContactElements() or []
        except Exception:
            elems = []
        traces = sim._safety_trace
        gap = float(traces[-1].get("min_surface_gap", float("nan"))) if traces else float("nan")
        recs.append({
            "step": i, "wall_s": wall, "n_contacts": int(npts), "n_values": int(cf.size),
            "ratio_vals_per_contact": (float(cf.size) / npts) if npts else None,
            "normal_impulse_sum": float(cf[0::3].sum()) if cf.size >= 3 else 0.0,
            "normal_impulse_max": float(cf[0::3].max()) if cf.size >= 3 else 0.0,
            "friction_abs_sum": float(np.abs(cf[1::3]).sum() + np.abs(cf[2::3]).sum()) if cf.size >= 3 else 0.0,
            "constraint_forces": cf.tolist(),
            "contact_elements_head": [list(map(int, e)) for e in elems[:5]],
            "min_surface_gap_mm": gap,
            "xtip_mm": float((sim.inserted_lengths or [float("nan")])[0]),
            "tip": np.asarray(sim.instrument_tips()[0]["tip_pos_mm"], float).tolist(),
        })
        print(f"[STEP] {i} wall={wall:.1f}s contacts={npts} ncf={cf.size} "
              f"nimp={recs[-1]['normal_impulse_sum']:.4e} gap={gap:+.4f}", flush=True)

    sim.close()
    tag = args.tag or f"cf{args.cf}"
    out = {
        "tag": tag, "cf_enabled": bool(args.cf), "dt_env_s": DT_ENV,
        "dt_sub_s": 0.003, "seed": args.seed, "v_cmd": args.v,
        "build_s": build_s, "records": recs,
        "note": "constraintForces = LCP 乘子（冲量 kg*mm/s = mN*s）；力[mN] = 冲量/dt",
    }
    f = Path(args.outdir) / f"beam_forces_{tag}.json"
    f.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print("saved", f)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
