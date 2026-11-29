"""A11 / T1：真实失败位置的局部静态接触（三角网格后端，刚性探针球）。

设计（可以同时判读"有无接触"和"接触是否有效"）：
  - 探针球 r=0.1015 放在失败前一帧真实尖端位置，真实实体间隙 = +0.020505 mm；
  - 弹簧刚度 k=1.0 N/mm，恒定力 0.2 N 指向最近壁面 → 无接触时自由位移 0.2 mm；
  - 有接触时，探针只允许再走 ~0.0005 mm 就被 0.02 mm 接触皮挡住；
  - 逐子步记录：SOFA 实际位置、独立几何真最近点实体间隙、ContactListener 接触数。

场景与生产一致：FreeMotionAnimationLoop + DefaultPipeline(LMD 0.02/0.5) +
FrictionContactConstraint + LCPConstraintSolver(tol 1e-4, maxIt 3000, build_lcp=False)；
血管为 181,848 面碰撞 OBJ（Tri+Line+Point），全部节点在 init 之前建立。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ENDO = Path(__file__).resolve().parents[4]
OUT = Path(__file__).resolve().parents[1] / "results"
OUT.mkdir(parents=True, exist_ok=True)
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
R = 0.1015
P0 = np.array([79.53726083, 109.96447016, 35.94227689])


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


def cpt(P, A, B, C):
    AB = B - A; AC = C - A; AP = P - A
    d1 = AB @ AP; d2 = AC @ AP
    if d1 <= 0 and d2 <= 0:
        return A
    BP = P - B; d3 = AB @ BP; d4 = AC @ BP
    if d3 >= 0 and d4 <= d3:
        return B
    vc = d1 * d4 - d3 * d2
    if vc <= 0 <= d1 and d3 <= 0:
        return A + AB * (d1 / (d1 - d3))
    CP = P - C; d5 = AB @ CP; d6 = AC @ CP
    if d6 >= 0 and d5 <= d6:
        return C
    vb = d5 * d2 - d1 * d6
    if vb <= 0 <= d2 and d6 <= 0:
        return A + AC * (d2 / (d2 - d6))
    va = d3 * d6 - d5 * d4
    if va <= 0 and (d4 - d3) >= 0 and (d5 - d6) >= 0:
        return B + (C - B) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)))
    den = 1.0 / (va + vb + vc)
    return A + AB * (vb * den) + AC * (vc * den)


class Nearest:
    def __init__(self, V, F):
        self.V, self.F = V, F
        self.tree = cKDTree(V[F].mean(axis=1))

    def __call__(self, P):
        P = np.asarray(P, float)
        best = (np.inf, None, None)
        for t in self.tree.query_ball_point(P, 0.8):
            tp = self.V[self.F[t]]
            cp = cpt(P, tp[0], tp[1], tp[2])
            d = float(np.linalg.norm(cp - P))
            if d < best[0]:
                best = (d, int(t), cp)
        return best


def build(intersection, vessel_channels=("triangle", "line", "point"),
          response="FrictionContactConstraint"):
    import Sofa
    import SofaRuntime
    for p in ("Sofa.Component.AnimationLoop", "Sofa.Component.Collision.Detection.Algorithm",
              "Sofa.Component.Collision.Detection.Intersection",
              "Sofa.Component.Collision.Response.Contact", "Sofa.Component.Collision.Geometry",
              "Sofa.Component.Constraint.Lagrangian.Correction",
              "Sofa.Component.Constraint.Lagrangian.Solver", "Sofa.Component.LinearSolver.Direct",
              "Sofa.Component.ODESolver.Backward", "Sofa.Component.IO.Mesh",
              "Sofa.Component.Topology.Mapping", "Sofa.Component.Topology.Container.Constant",
              "Sofa.Component.StateContainer", "Sofa.Component.Mass",
              "Sofa.Component.SolidMechanics.Spring", "Sofa.Component.MechanicalLoad"):
        SofaRuntime.importPlugin(p)

    root = Sofa.Core.Node("root")
    root.gravity = [0, 0, 0]
    root.dt = 0.003
    root.addObject("FreeMotionAnimationLoop")
    root.addObject("DefaultPipeline", draw="0", depth="6", verbose="0")
    root.addObject("BruteForceBroadPhase")
    root.addObject("BVHNarrowPhase")
    if intersection == "LMD":
        root.addObject("LocalMinDistance", contactDistance=0.02, alarmDistance=0.5,
                       angleCone=0.02, name="intersection")
    else:
        root.addObject("DiscreteIntersection", name="intersection")
    root.addObject("DefaultContactManager", response=response)
    root.addObject("LCPConstraintSolver", mu=0.1, tolerance=1e-4, maxIt=3000,
                   name="LCP", build_lcp=False)

    ves = root.addChild("vesselTree")
    ves.addObject("MeshObjLoader", filename=str(MESH), flipNormals=False, name="meshLoader")
    ves.addObject("MeshTopology", position="@meshLoader.position",
                  triangles="@meshLoader.triangles")
    ves.addObject("MechanicalObject", name="dofs", src="@meshLoader")
    tri = ves.addObject("TriangleCollisionModel", moving=False, simulated=False,
                        bothSide=False, name="vessel_triangles")
    if "line" in vessel_channels:
        ves.addObject("LineCollisionModel", moving=False, simulated=False, name="vessel_lines")
    if "point" in vessel_channels:
        ves.addObject("PointCollisionModel", moving=False, simulated=False, name="vessel_points")

    probe = root.addChild("probe")
    probe.addObject("EulerImplicitSolver", rayleighStiffness=0.5, rayleighMass=0.5)
    probe.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
    mo = probe.addObject("MechanicalObject", name="dofs", template="Vec3d",
                         position=[list(map(float, P0))], velocity=[[0.0, 0.0, 0.0]])
    probe.addObject("UniformMass", totalMass=1e-4)
    probe.addObject("RestShapeSpringsForceField", points=[0], stiffness=1.0, angularStiffness=0.0)
    ball = probe.addObject("SphereCollisionModel", name="ball", listRadius=[R],
                           proximity=0.0, group=1)
    probe.addObject("LinearSolverConstraintCorrection", name="cc")
    ff = probe.addObject("ConstantForceField", indices=[0], totalForce=[0.0, 0.0, 0.0],
                         name="push")
    lst = root.addObject("ContactListener", name="cl",
                         collisionModel1=tri.getLinkPath(),
                         collisionModel2=ball.getLinkPath())
    Sofa.Simulation.init(root)
    return root, mo, ff, lst, tri, ball


def run(tag, n, n_steps=400, intersection="LMD",
        channels=("triangle", "line", "point")):
    import Sofa
    root, mo, ff, lst, tri, ball = build(intersection, channels)
    nrm = n / max(np.linalg.norm(n), 1e-12)
    ff.totalForce.value = list(map(float, nrm * 0.2))
    near = Nearest(*load_obj(MESH))
    d0, t0, _ = near(P0)
    traj, gaps, con = [], [], []
    for i in range(n_steps):
        Sofa.Simulation.animate(root, 0.003)
        p = np.asarray(mo.position.value[0], float)
        d, t, _ = near(p)
        traj.append(p.tolist())
        gaps.append(d - R)
        con.append(len(lst.getContactPoints()))
    traj = np.asarray(traj)
    along = float(np.dot(traj[-1] - P0, nrm))
    res = {
        "tag": tag, "intersection": intersection, "vessel_channels": list(channels),
        "anchor": P0.tolist(), "toward_wall": nrm.tolist(),
        "anchor_true_gap_mm": float(d0 - R),
        "free_travel_mm": 0.2,
        "final_along_mm": along,
        "final_true_gap_mm": float(gaps[-1]),
        "min_true_gap_mm": float(np.min(gaps)),
        "max_contacts": int(np.max(con)),
        "final_pos": traj[-1].tolist(),
        "gap_head": [float(x) for x in gaps[:12]],
        "gap_tail": [float(x) for x in gaps[-6:]],
        "contact_head": [int(x) for x in con[:12]],
        "contact_tail": [int(x) for x in con[-6:]],
    }
    Sofa.Simulation.unload(root)
    print(json.dumps(res, indent=2, ensure_ascii=False))
    return res


def main():
    n = np.array([-0.05939757456499033, 0.4881972718258809, 0.8707096829124868])
    results = []
    results.append(run("T1_tri_line_point", n, intersection="LMD",
                       channels=("triangle", "line", "point")))
    results.append(run("T1_triangle_only", n, intersection="LMD",
                       channels=("triangle",)))
    (OUT / "a11_t1_static.json").write_text(json.dumps(results, indent=2, ensure_ascii=False))
    print("written", OUT / "a11_t1_static.json")


if __name__ == "__main__":
    main()
