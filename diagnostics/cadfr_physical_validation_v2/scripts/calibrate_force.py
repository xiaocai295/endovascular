"""已知载荷接触标定：验证 LCPConstraintSolver.constraintForces 的单位与语义。

场景（极简，mm-kg-s）：
  - 静态平面（2 个三角面，y=0）
  - 单个刚体球（SphereCollisionModel，半径 r），受恒定重力 F = m*g 向下
  - FreeMotionAnimationLoop + EulerImplicit + CGLinearSolver +
    LinearSolverConstraintCorrection + LocalMinDistance(0.02/0.5) +
    DefaultContactManager(FrictionContactConstraint) + LCPConstraintSolver(build_lcp=False)

判据：
  - 静止后，若 constraintForces ≈ m*g*dt → 是冲量（N·s）；若 ≈ m*g → 是力（N）
  - dt 减半时，冲量应减半、力应不变
  - 无接触（球未落到位）时输出应为 0 / 空

用法：python calibrate_force.py --dt 0.003 --mass 1e-6 --radius 0.5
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

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent

G_MM_S2 = 9810.0


def write_plane_obj(path: Path, half: float = 5.0) -> Path:
    path.write_text(
        "v -{h} 0 -{h}\n"
        "v  {h} 0 -{h}\n"
        "v  {h} 0  {h}\n"
        "v -{h} 0  {h}\n"
        "f 1 2 3\n"
        "f 1 3 4\n".format(h=half),
        encoding="utf-8",
    )
    return path


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dt", type=float, default=0.003)
    ap.add_argument("--mass", type=float, default=1e-6)      # kg
    ap.add_argument("--radius", type=float, default=0.5)     # mm
    ap.add_argument("--drop", type=float, default=1.0)       # mm (initial gap)
    ap.add_argument("--steps", type=int, default=120)
    ap.add_argument("--tag", default="")
    args = ap.parse_args()

    import Sofa
    import Sofa.Core

    root = Sofa.Core.Node("root")
    root.addObject("RequiredPlugin", pluginName=[
        "Sofa.Component.AnimationLoop",
        "Sofa.Component.Collision.Detection.Algorithm",
        "Sofa.Component.Collision.Detection.Intersection",
        "Sofa.Component.Collision.Response.Contact",
        "Sofa.Component.Constraint.Lagrangian.Correction",
        "Sofa.Component.Constraint.Lagrangian.Solver",
        "Sofa.Component.LinearSolver.Direct",
        "Sofa.Component.LinearSolver.Iterative",
        "Sofa.Component.Mass",
        "Sofa.Component.ODESolver.Backward",
        "Sofa.Component.SolidMechanics.FEM.Elastic",
        "Sofa.Component.StateContainer",
        "Sofa.Component.Topology.Container.Constant",
        "Sofa.Component.Topology.Container.Dynamic",
        "Sofa.Component.Topology.Mapping",
        "Sofa.Component.Engine.Generate",
        "Sofa.Component.MechanicalLoad",
        "Sofa.Component.IO.Mesh",
    ])
    root.addObject("FreeMotionAnimationLoop")
    root.addObject("DefaultPipeline", draw="0", depth="6", verbose="0")
    root.addObject("BruteForceBroadPhase")
    root.addObject("BVHNarrowPhase")
    root.addObject("LocalMinDistance", contactDistance=0.02, alarmDistance=0.5,
                   angleCone=0.02, name="lmd")
    root.addObject("DefaultContactManager", response="FrictionContactConstraint")
    lcp = root.addObject("LCPConstraintSolver", mu=0.1, tolerance=1e-4, maxIt=3000,
                         build_lcp=False, computeConstraintForces=True, name="LCP")

    plane = root.addChild("plane")
    obj = write_plane_obj(OUT / "results/calib_plane.obj")
    plane.addObject("MeshObjLoader", filename=str(obj), name="loader", flipNormals=False)
    plane.addObject("MeshTopology", position="@loader.position", triangles="@loader.triangles")
    plane.addObject("MechanicalObject", name="dofs", src="@loader")
    plane.addObject("TriangleCollisionModel", moving=False, simulated=False, bothSide=True,
                    name="plane_tri")
    plane.addObject("LineCollisionModel", moving=False, simulated=False)

    ball = root.addChild("ball")
    ball.addObject("EulerImplicitSolver", rayleighStiffness=0.2, rayleighMass=0.1)
    ball.addObject("CGLinearSolver", iterations=100, tolerance=1e-10, threshold=1e-10)
    ball.addObject("MechanicalObject", template="Rigid3d", name="dofs",
                   position=[0.0, args.radius + args.drop, 0.0,
                             0.0, 0.0, 0.0, 1.0], showObject=False)
    ball.addObject("UniformMass", totalMass=args.mass)
    ball.addObject("SphereCollisionModel", radius=args.radius, proximity=0.0, group=1,
                   name="ball_sphere")
    ball.addObject("LinearSolverConstraintCorrection", wire_optimization="false",
                   printLog=False)
    ball.addObject("ConstantForceField", totalForce=[0.0, -args.mass * G_MM_S2, 0.0])

    listener = root.addObject("ContactListener", name="plane_ball_listener",
                              collisionModel1=plane.plane_tri.getLinkPath(),
                              collisionModel2=ball.ball_sphere.getLinkPath())

    Sofa.Simulation.init(root)

    recs = []
    t0 = time.time()
    for i in range(args.steps):
        Sofa.Simulation.animate(root, args.dt)
        try:
            cf = np.asarray(lcp.constraintForces.value, dtype=float).reshape(-1)
        except Exception as exc:  # noqa: BLE001
            cf = np.array([np.nan])
            if i == 0:
                print("constraintForces read error:", exc, flush=True)
        try:
            npts = len(listener.getContactPoints() or [])
        except Exception:
            npts = -1
        pos = np.asarray(ball.dofs.position.value, dtype=float)[0]
        vel = np.asarray(ball.dofs.velocity.value, dtype=float)[0]
        fg = {}
        try:
            fg = {k: len(v) for k, v in lcp.f_graph.value.items()}
        except Exception:
            pass
        recs.append({
            "step": i, "n_contacts": int(npts), "n_constraint_values": int(cf.size),
            "constraint_forces": cf.tolist(), "sphere_y": float(pos[1]),
            "vel_y": float(vel[1]), "f_graph_len": fg,
        })
        if i % 20 == 0 or i < 5:
            print(f"step {i:3d} y={pos[1]:8.4f} vy={vel[1]:9.4f} contacts={npts} "
                  f"ncf={cf.size} cf={np.round(cf[:6], 9).tolist()}", flush=True)

    tag = args.tag or f"dt{args.dt}_m{args.mass}_r{args.radius}"
    res = {
        "tag": tag, "dt": args.dt, "mass_kg": args.mass, "radius_mm": args.radius,
        "gravity_mm_s2": G_MM_S2,
        "weight_N": args.mass * G_MM_S2 / 1000.0,
        "expected_impulse_Ns": args.mass * G_MM_S2 / 1000.0 * args.dt,
        "units": "mm-kg-s -> N = kg*mm/s^2/1000",
        "steps": recs, "elapsed_s": time.time() - t0,
    }
    out_f = OUT / "results" / f"calib_{tag}.json"
    out_f.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"\nweight={res['weight_N']:.6f} N  expected_impulse={res['expected_impulse_Ns']:.9f} N.s")
    print("saved", out_f)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
