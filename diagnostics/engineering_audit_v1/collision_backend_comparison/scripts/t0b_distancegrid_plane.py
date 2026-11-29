"""T0b：SOFA 原生距离场碰撞后端的最小可用性验证。

用解析平面 d(x,y,z)=z（自由空间在 z>0）手工写 .raw 距离网格，
配合 RigidDistanceGridCollisionModel + DiscreteIntersection，
检验：插件加载、组件创建、Sphere–DistanceGrid 交集、接触距离/法向读数。
SReal 在 SOFA 默认编译下是 double，故 .raw 用 float64。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "results"
SCN = HERE.parent / "scenes"
OUT.mkdir(parents=True, exist_ok=True)
SCN.mkdir(parents=True, exist_ok=True)

R = 0.1015
CD = 0.02


def write_plane_raw(path, box, n, dtype=np.float64):
    """d = z （mm），网格节点上解析取值。"""
    (x0, y0, z0), (x1, y1, z1) = box
    xs = np.linspace(x0, x1, n)
    ys = np.linspace(y0, y1, n)
    zs = np.linspace(z0, z1, n)
    Z, Y, X = np.meshgrid(zs, ys, xs, indexing="ij")   # SOFA 索引顺序：x 最快
    d = Z.astype(dtype)
    d.tofile(path)
    return d.shape


def main():
    import Sofa
    import SofaRuntime
    SofaRuntime.importPlugin("Sofa.Component.AnimationLoop")
    SofaRuntime.importPlugin("Sofa.Component.Collision.Detection.Algorithm")
    SofaRuntime.importPlugin("Sofa.Component.Collision.Detection.Intersection")
    SofaRuntime.importPlugin("Sofa.Component.Collision.Response.Contact")
    SofaRuntime.importPlugin("Sofa.Component.Collision.Geometry")
    SofaRuntime.importPlugin("Sofa.Component.Constraint.Lagrangian.Correction")
    SofaRuntime.importPlugin("Sofa.Component.Constraint.Lagrangian.Solver")
    SofaRuntime.importPlugin("Sofa.Component.LinearSolver.Direct")
    SofaRuntime.importPlugin("Sofa.Component.ODESolver.Backward")
    SofaRuntime.importPlugin("Sofa.Component.StateContainer")
    SofaRuntime.importPlugin("Sofa.Component.Mass")
    for p in ("SofaDistanceGrid", "SofaImplicitField"):
        try:
            SofaRuntime.importPlugin(p)
            print("plugin loaded:", p)
        except Exception as e:
            print("plugin FAILED:", p, e)

    n = 21
    box = ((-1.0, -1.0, -1.0), (1.0, 1.0, 1.0))
    raw = SCN / "t0b_plane.raw"
    shp = write_plane_raw(raw, box, n)
    print("raw written", raw, "shape", shp, "bytes", raw.stat().st_size)

    results = []
    for gap in (0.05, 0.019, 0.0, -0.03, -0.09):
        root = Sofa.Core.Node("root")
        root.gravity = [0, 0, 0]
        root.dt = 0.003
        root.addObject("RequiredPlugin", pluginName="SofaDistanceGrid")
        root.addObject("FreeMotionAnimationLoop")
        root.addObject("DefaultPipeline", draw="0", depth="6", verbose="0")
        root.addObject("BruteForceBroadPhase")
        root.addObject("BVHNarrowPhase")
        root.addObject("DiscreteIntersection", name="intersection")
        root.addObject("DefaultContactManager", response="FrictionContactConstraint")
        root.addObject("LCPConstraintSolver", mu=0.1, tolerance=1e-4, maxIt=3000,
                       name="LCP", build_lcp=False)
        ves = root.addChild("vessel")
        dg = ves.addObject("RigidDistanceGridCollisionModel",
                           name="grid",
                           fileRigidDistanceGrid=str(raw),
                           nx=n, ny=n, nz=n,
                           box=[list(box[0]), list(box[1])],
                           scale="1.0", usePoints="0", proximity="0.0")
        pr = root.addChild("probe")
        pr.addObject("EulerImplicitSolver", rayleighStiffness=0.2, rayleighMass=0.2)
        pr.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
        z = R + gap
        mo = pr.addObject("MechanicalObject", name="dofs", template="Vec3d",
                          position=[[0.0, 0.0, float(z)]], velocity=[[0.0, 0.0, 0.0]])
        pr.addObject("UniformMass", totalMass=1e-3)
        pr.addObject("RestShapeSpringsForceField", points=[0], stiffness=0.01,
                     angularStiffness=0.0)
        ball = pr.addObject("SphereCollisionModel", name="ball", listRadius=[R],
                            proximity=0.0, group=1)
        pr.addObject("LinearSolverConstraintCorrection", name="cc")
        lst = root.addObject("ContactListener", name="cl",
                             collisionModel1=dg.getLinkPath(),
                             collisionModel2=ball.getLinkPath())
        Sofa.Simulation.init(root)
        Sofa.Simulation.animate(root, 0.003)
        cps = lst.getContactPoints()
        rec = {"sphere_center_z": float(z), "true_gap": float(gap),
               "n_contacts": len(cps)}
        if len(cps):
            c0 = dict(cps[0])
            rec["contact0_keys"] = sorted(c0.keys())
            for k in ("distance", "normal"):
                if k in c0:
                    v = c0[k]
                    rec[k] = list(map(float, v)) if hasattr(v, "__len__") else float(v)
        print(json.dumps(rec, ensure_ascii=False))
        results.append(rec)
        Sofa.Simulation.unload(root)
    (OUT / "t0b_distancegrid_plane.json").write_text(
        json.dumps(results, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
