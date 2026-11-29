"""A13 / T1：三角网格 vs 距离场 的接触覆盖对照（仅检测，单子步读数）。

特征点定义（由真实网格给出）：
  interior : 三角面 4499 的重心（投影必在面内）
  edge     : 失败点邻域内最近棱的中点
  vertex   : 顶点 3196（3548 帧的真实最近特征）
球心 = 特征点 + 法向*(R+gap)，逐 gap 读取接触数。
响应统一用 FrictionContactConstraint（LCP），探针用极硬弹簧固定，
只读第一个子步的接触数（不依赖响应稳定性）。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ENDO = Path(__file__).resolve().parents[4]
OUT = Path(__file__).resolve().parents[1] / "results"
SCN = Path(__file__).resolve().parents[1] / "scenes"
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
R = 0.1015
CD = 0.02
ALARM = 0.5
P0 = np.array([79.53726083, 109.96447016, 35.94227689])
HALF = 0.6
CENTER = P0.copy()
NGRID = 61


def load_obj(path):
    v, f = [], []
    with open(path) as fh:
        for line in fh:
            if line.startswith("v "):
                p = line.split()
                v.append((float(p[1]), float(p[2]), float(p[3])))
            elif line.startswith("f "):
                idx = [int(t.split("/")[0]) - 1 for t in line.split()[1:]]
                if len(idx) == 3:
                    f.append(idx)
    return np.asarray(v, dtype=np.float64), np.asarray(f, dtype=np.int64)


def main():
    import Sofa
    import SofaRuntime
    for p in ("Sofa.Component.AnimationLoop", "Sofa.Component.Collision.Detection.Algorithm",
              "Sofa.Component.Collision.Detection.Intersection",
              "Sofa.Component.Collision.Response.Contact", "Sofa.Component.Collision.Geometry",
              "Sofa.Component.Constraint.Lagrangian.Correction",
              "Sofa.Component.Constraint.Lagrangian.Solver", "Sofa.Component.LinearSolver.Direct",
              "Sofa.Component.ODESolver.Backward", "Sofa.Component.IO.Mesh",
              "Sofa.Component.Topology.Mapping", "Sofa.Component.Topology.Container.Constant",
              "Sofa.Component.StateContainer", "Sofa.Component.Mass"):
        SofaRuntime.importPlugin(p)
    SofaRuntime.importPlugin("SofaDistanceGrid")

    V, F = load_obj(MESH)
    tri = V[F]
    fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    fn = fn / np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-30)
    tree = cKDTree(tri.mean(axis=1))

    q_int = tri[4499].mean(axis=0)
    n_int = fn[4499].copy()
    q_ver = V[3196].copy()
    dd, t_ver = cKDTree(tri.mean(axis=1)).query(q_ver + n_int * 0.05)
    n_ver = fn[t_ver].copy()
    # 最近棱中点
    best = None
    for t in tree.query_ball_point(P0, 0.5):
        for a, b in ((0, 1), (1, 2), (2, 0)):
            ia, ib = F[t][a], F[t][b]
            qq = 0.5 * (V[ia] + V[ib])
            dq = float(np.linalg.norm(qq - P0))
            if best is None or dq < best[0]:
                best = (dq, qq, fn[t].copy(), int(t), int(ia), int(ib))
    q_edge, n_edge = best[1], best[2]
    print("interior", np.round(q_int, 4), "vertex", np.round(q_ver, 4),
          "edge", np.round(q_edge, 4), "edge_tri", best[3])

    def tri_scene(q, nrm, gap, channels):
        root = Sofa.Core.Node("root")
        root.gravity = [0, 0, 0]
        root.dt = 0.003
        root.addObject("FreeMotionAnimationLoop")
        root.addObject("DefaultPipeline", draw="0", depth="6", verbose="0")
        root.addObject("BruteForceBroadPhase")
        root.addObject("BVHNarrowPhase")
        root.addObject("LocalMinDistance", contactDistance=CD, alarmDistance=ALARM,
                       angleCone=0.02, name="intersection")
        root.addObject("DefaultContactManager", response="FrictionContactConstraint")
        root.addObject("LCPConstraintSolver", mu=0.1, tolerance=1e-4, maxIt=3000,
                       name="LCP", build_lcp=False)
        ves = root.addChild("vessel")
        ves.addObject("MeshObjLoader", filename=str(MESH), flipNormals=False, name="meshLoader")
        ves.addObject("MeshTopology", position="@meshLoader.position",
                      triangles="@meshLoader.triangles")
        ves.addObject("MechanicalObject", name="dofs", src="@meshLoader")
        tm = ves.addObject("TriangleCollisionModel", moving=False, simulated=False,
                           name="vessel_triangles")
        if "line" in channels:
            ves.addObject("LineCollisionModel", moving=False, simulated=False,
                          name="vessel_lines")
        if "point" in channels:
            ves.addObject("PointCollisionModel", moving=False, simulated=False,
                          name="vessel_points")
        pr = root.addChild("probe")
        pr.addObject("EulerImplicitSolver", rayleighMass=1.0)
        pr.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
        c = q + nrm * (R + gap)
        pr.addObject("MechanicalObject", name="dofs", template="Vec3d",
                     position=[list(map(float, c))], velocity=[[0.0, 0.0, 0.0]])
        pr.addObject("UniformMass", totalMass=1e-3)
        pr.addObject("RestShapeSpringsForceField", points=[0], stiffness=1e4,
                     angularStiffness=0.0)
        ball = pr.addObject("SphereCollisionModel", name="ball", listRadius=[R],
                            proximity=0.0, group=1)
        pr.addObject("LinearSolverConstraintCorrection", name="cc")
        root.addObject("ContactListener", name="cl", collisionModel1=tm.getLinkPath(),
                       collisionModel2=ball.getLinkPath())
        Sofa.Simulation.init(root)
        Sofa.Simulation.animate(root, 0.003)
        n = len(root.getObject("cl").getContactPoints())
        Sofa.Simulation.unload(root)
        return n

    def sdf_scene(q, nrm, gap):
        raw = SCN / "a12_local_020um.raw"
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
        ves.addObject("MechanicalObject", name="dofs", template="Rigid3d",
                      position=[[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]])
        dg = ves.addObject("RigidDistanceGridCollisionModel", name="grid",
                           fileRigidDistanceGrid=str(raw), nx=NGRID, ny=NGRID, nz=NGRID,
                           box=[list(CENTER - HALF), list(CENTER + HALF)], scale="1.0",
                           usePoints="0", proximity="0.0", moving=False, simulated=False)
        pr = root.addChild("probe")
        pr.addObject("EulerImplicitSolver", rayleighMass=1.0)
        pr.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
        c = q + nrm * (R + gap)
        pr.addObject("MechanicalObject", name="dofs", template="Vec3d",
                     position=[list(map(float, c))], velocity=[[0.0, 0.0, 0.0]])
        pr.addObject("UniformMass", totalMass=1e-3)
        pr.addObject("RestShapeSpringsForceField", points=[0], stiffness=1e4,
                     angularStiffness=0.0)
        ball = pr.addObject("SphereCollisionModel", name="ball", listRadius=[R],
                            proximity=0.0, group=1)
        pr.addObject("LinearSolverConstraintCorrection", name="cc")
        root.addObject("ContactListener", name="cl", collisionModel1=dg.getLinkPath(),
                       collisionModel2=ball.getLinkPath())
        Sofa.Simulation.init(root)
        Sofa.Simulation.animate(root, 0.003)
        n = len(root.getObject("cl").getContactPoints())
        Sofa.Simulation.unload(root)
        return n

    gaps = [0.05, 0.03, 0.019, 0.0, -0.03, -0.09]
    out = {"features": {"interior": q_int.tolist(), "edge": q_edge.tolist(),
                        "vertex": q_ver.tolist()},
           "edge_tri": int(best[3]), "coverage": {}}
    for fname, (q, nn) in (("interior", (q_int, n_int)),
                           ("edge", (q_edge, n_edge)),
                           ("vertex", (q_ver, n_ver))):
        row = {}
        for g in gaps:
            row[f"{g:+.3f}"] = {
                "triangle_only": tri_scene(q, nn, g, ("triangle",)),
                "tri_line_point": tri_scene(q, nn, g, ("triangle", "line", "point")),
                "sdf": sdf_scene(q, nn, g),
            }
        out["coverage"][fname] = row
        print(fname, json.dumps(row, ensure_ascii=False))
    (OUT / "a13_coverage.json").write_text(json.dumps(out, indent=2, ensure_ascii=False))
    print("written", OUT / "a13_coverage.json")


if __name__ == "__main__":
    main()
