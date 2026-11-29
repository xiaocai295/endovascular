"""已知载荷标定（Sphere–Sphere）：确定 constraintForces 的量纲与"力/冲量"语义。

场景：小球（r=0.5 mm，m=1e-6 kg）压在静态大球（R=50 mm）上，重力 g=9810 mm/s²。
稳态时法向冲量应为 m*g*dt（若为冲量）或 m*g（若为力）。
再以 dt 减半复核：冲量随 dt 线性、力不变。

同时记录每步约束值个数与接触数，验证 3 值/接触的布局。
"""
from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import numpy as np

os.environ.setdefault("DISPLAY", ":99")
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(k, "1")

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
G = 9810.0  # mm/s^2

PLUGINS = [
    "Sofa.Component.AnimationLoop",
    "Sofa.Component.Collision.Detection.Algorithm",
    "Sofa.Component.Collision.Detection.Intersection",
    "Sofa.Component.Collision.Response.Contact",
    "Sofa.Component.Collision.Geometry",
    "Sofa.Component.Constraint.Lagrangian.Correction",
    "Sofa.Component.Constraint.Lagrangian.Solver",
    "Sofa.Component.LinearSolver.Iterative",
    "Sofa.Component.Mass",
    "Sofa.Component.ODESolver.Backward",
    "Sofa.Component.StateContainer",
    "Sofa.Component.MechanicalLoad",
]


def run(dt: float, mass: float, r_small: float, r_big: float, steps: int, settle_from: int):
    import Sofa
    import Sofa.Core

    root = Sofa.Core.Node("root")
    root.addObject("RequiredPlugin", pluginName=PLUGINS)
    root.addObject("FreeMotionAnimationLoop")
    root.addObject("DefaultPipeline", draw="0", depth="6", verbose="0")
    root.addObject("BruteForceBroadPhase")
    root.addObject("BVHNarrowPhase")
    root.addObject("LocalMinDistance", contactDistance=0.02, alarmDistance=0.5,
                   angleCone=0.02, name="lmd")
    root.addObject("DefaultContactManager", response="FrictionContactConstraint")
    lcp = root.addObject("LCPConstraintSolver", mu=0.1, tolerance=1e-4, maxIt=3000,
                         build_lcp=False, computeConstraintForces=True, name="LCP")

    ball = root.addChild("ball")
    ball.addObject("EulerImplicitSolver", rayleighStiffness=0.2, rayleighMass=0.1)
    ball.addObject("CGLinearSolver", iterations=200, tolerance=1e-12, threshold=1e-12)
    ball.addObject("MechanicalObject", template="Rigid3d", name="dofs",
                   position=[0.0, r_big + r_small - 0.01, 0.0, 0.0, 0.0, 0.0, 1.0])
    ball.addObject("UniformMass", totalMass=mass)
    s1 = ball.addObject("SphereCollisionModel", radius=r_small, proximity=0.0, group=1,
                        name="ball_sphere")
    ball.addObject("UncoupledConstraintCorrection")
    ball.addObject("ConstantForceField", totalForce=[0.0, -mass * G, 0.0])

    ground = root.addChild("ground")
    ground.addObject("MechanicalObject", template="Rigid3d", name="dofs",
                     position=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    s2 = ground.addObject("SphereCollisionModel", radius=r_big, proximity=0.0, group=0,
                          name="ground_sphere")
    lis = root.addObject("ContactListener", name="lis",
                         collisionModel1=s2.getLinkPath(), collisionModel2=s1.getLinkPath())

    Sofa.Simulation.init(root)
    recs = []
    for i in range(steps):
        Sofa.Simulation.animate(root, dt)
        cf = np.asarray(lcp.constraintForces.value, dtype=float).reshape(-1)
        ncontacts = len(lis.getContactPoints() or [])
        pos = np.asarray(ball.dofs.position.value, dtype=float)[0]
        vel = np.asarray(ball.dofs.velocity.value, dtype=float)[0]
        normals = cf[0::3] if cf.size >= 3 else np.array([])
        recs.append({
            "step": i, "n_contacts": int(ncontacts), "n_values": int(cf.size),
            "constraint_forces": cf.tolist(),
            "normal_impulse_sum": float(normals.sum()) if normals.size else 0.0,
            "normal_impulse_max": float(normals.max()) if normals.size else 0.0,
            "sphere_y": float(pos[1]), "vy": float(vel[1]),
        })
    return recs


def summary(recs, settle_from):
    tail = [r for r in recs if r["step"] >= settle_from]
    if not tail:
        return {}
    imp = np.array([r["normal_impulse_sum"] for r in tail])
    vy = np.array([r["vy"] for r in tail])
    return {
        "steps_tail": len(tail),
        "median_normal_impulse": float(np.median(imp)),
        "mean_normal_impulse": float(imp.mean()),
        "std_normal_impulse": float(imp.std()),
        "median_abs_vy": float(np.median(np.abs(vy))),
        "n_values_mode": int(np.bincount([r["n_values"] for r in tail]).argmax()),
        "n_contacts_mode": int(np.bincount([r["n_contacts"] for r in tail]).argmax()),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mass", type=float, default=1e-6)
    ap.add_argument("--steps", type=int, default=400)
    ap.add_argument("--settle-from", type=int, default=200)
    ap.add_argument("--tag", default="calib")
    args = ap.parse_args()

    mass, r_small, r_big = args.mass, 0.5, 50.0
    weight_mN = mass * G
    out = {"mass_kg": mass, "r_small_mm": r_small, "r_big_mm": r_big,
           "gravity_mm_s2": G, "weight_mN": weight_mN,
           "weight_N": weight_mN / 1000.0, "runs": {}}
    for dt in (0.003, 0.0015):
        t0 = time.time()
        recs = run(dt, mass, r_small, r_big, args.steps, args.settle_from)
        s = summary(recs, args.settle_from)
        s["dt"] = dt
        s["expected_impulse_mN_s"] = weight_mN * dt
        s["ratio_median_over_expected"] = (s["median_normal_impulse"]
                                           / (weight_mN * dt)) if dt else None
        s["elapsed_s"] = time.time() - t0
        out["runs"][f"dt{dt}"] = {"summary": s, "records": recs}
        print(f"dt={dt}: median_impulse={s['median_normal_impulse']:.6e} "
              f"expected={weight_mN*dt:.6e} ratio={s['ratio_median_over_expected']:.4f} "
              f"n_values={s['n_values_mode']} n_contacts={s['n_contacts_mode']} "
              f"|vy|={s['median_abs_vy']:.3e}", flush=True)

    f = OUT / "results" / f"calib_sphere_{args.tag}.json"
    f.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print("saved", f)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
