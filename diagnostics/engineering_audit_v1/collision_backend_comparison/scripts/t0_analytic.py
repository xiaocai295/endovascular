"""T0：解析几何静态/动态正对照（接触接口读数正确性）。

背景：此前 a05 最小场景"始终 0 接触"的原因已定位——测试球被放在四边形
**共享对角线正上方**，投影落在棱上，被 LocalMinDistance 的
`alpha>1e-6 && beta>1e-6 && alpha+beta<0.999999` 判据拒绝。这本身就是
顶点/棱接触盲区的直接复现。

T0 用例（z=0 平面，法向 +z，球从上方以 5 mm/s 下落，半径 0.1015）：
  A 面内  : 球心投影落在三角形内部（x,y=0.30,0.30）
  B 棱上  : 球心投影落在两三角共享对角线（x,y=0,0）
  C 顶点  : 球心投影落在顶点 (1,1,0)
  D 顶点+Point 通道：在 C 的基础上给血管侧加 PointCollisionModel
判据：A 必须被稳定挡住（final gap ≈ +0.02 mm，速度归零）；
      B/C 若漏接触即为覆盖缺陷；D 用于检验 Sphere–Point 通道的响应符号/稳定性。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parents[1] / "results"
OUT.mkdir(parents=True, exist_ok=True)
SCN = Path(__file__).resolve().parents[1] / "scenes"
SCN.mkdir(parents=True, exist_ok=True)
R = 0.1015
CD = 0.02


def write_quad(path, half=1.0):
    V = [(-half, -half, 0.0), (half, -half, 0.0), (half, half, 0.0), (-half, half, 0.0)]
    F = [(1, 2, 3), (1, 3, 4)]
    with open(path, "w") as f:
        for v in V:
            f.write(f"v {v[0]} {v[1]} {v[2]}\n")
        for t in F:
            f.write(f"f {t[0]} {t[1]} {t[2]}\n")


def build(mesh, xy, v0=5.0, point_channel=False, both_side=False, gap0=0.05,
          spring=None):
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
    root = Sofa.Core.Node("root")
    root.gravity = [0, 0, 0]
    root.dt = 0.003
    root.addObject("FreeMotionAnimationLoop")
    root.addObject("DefaultPipeline", draw="0", depth="6", verbose="0")
    root.addObject("BruteForceBroadPhase")
    root.addObject("BVHNarrowPhase")
    root.addObject("LocalMinDistance", contactDistance=CD, alarmDistance=0.5,
                   angleCone=0.02, name="intersection")
    root.addObject("DefaultContactManager", response="FrictionContactConstraint")
    root.addObject("LCPConstraintSolver", mu=0.1, tolerance=1e-4, maxIt=3000,
                   name="LCP", build_lcp=False)
    ves = root.addChild("vessel")
    ves.addObject("MeshObjLoader", filename=str(mesh), flipNormals=False, name="meshLoader")
    ves.addObject("MeshTopology", position="@meshLoader.position",
                  triangles="@meshLoader.triangles")
    ves.addObject("MechanicalObject", name="dofs", src="@meshLoader")
    tri = ves.addObject("TriangleCollisionModel", moving=False, simulated=False,
                        bothSide=both_side, name="vessel_triangles")
    if point_channel:
        ves.addObject("PointCollisionModel", moving=False, simulated=False, name="vessel_points")
    pr = root.addChild("probe")
    pr.addObject("EulerImplicitSolver", rayleighStiffness=0.2, rayleighMass=0.2)
    pr.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
    mo = pr.addObject("MechanicalObject", name="dofs", template="Vec3d",
                      position=[[float(xy[0]), float(xy[1]), R + gap0]],
                      velocity=[[0.0, 0.0, -float(v0)]])
    pr.addObject("UniformMass", totalMass=1e-3)
    if spring is not None:
        pr.addObject("RestShapeSpringsForceField", points=[0], stiffness=float(spring),
                     angularStiffness=0.0)
    ball = pr.addObject("SphereCollisionModel", name="ball", listRadius=[R],
                        proximity=0.0, group=1)
    pr.addObject("UncoupledConstraintCorrection", name="cc", defaultCompliance=0.0)
    root.addObject("ContactListener", name="cl", collisionModel1=tri.getLinkPath(),
                   collisionModel2=ball.getLinkPath())
    return root, mo, ves, ball


def run(tag, xy, v0=5.0, point_channel=False, both_side=False, n=150, spring=None):
    import Sofa
    mesh = SCN / "t0_quad.obj"
    write_quad(mesh)
    root, mo, ves, ball = build(mesh, xy, v0, point_channel, both_side, spring=spring)
    lst = root.getObject("cl")
    Sofa.Simulation.init(root)
    zs, vz, con = [], [], []
    for i in range(n):
        Sofa.Simulation.animate(root, 0.003)
        p = np.asarray(mo.position.value[0], float)
        v = np.asarray(mo.velocity.value[0], float)
        zs.append(float(p[2]))
        vz.append(float(v[2]))
        con.append(len(lst.getContactPoints()))
    Sofa.Simulation.unload(root)
    res = {
        "tag": tag, "xy": list(xy), "v0_mm_s": v0, "point_channel": point_channel,
        "both_side": both_side, "spring": spring,
        "z_start": R + 0.05, "z_end": zs[-1],
        "gap_end_mm": zs[-1] - R,
        "min_z": min(zs),
        "min_gap_mm": min(zs) - R,
        "vz_end": vz[-1], "max_abs_vz": max(abs(x) for x in vz),
        "max_contacts": int(max(con)),
        "contacts_last": int(con[-1]),
        "z_head": [round(x, 6) for x in zs[:10]],
        "vz_head": [round(x, 3) for x in vz[:10]],
    }
    print(json.dumps({k: v for k, v in res.items() if not k.endswith("_head")},
                     ensure_ascii=False))
    return res


def main():
    res = []
    # 软弹簧(k=0.01 N/mm)+20 mm/s 初速：保证探针确实压到接触皮，同时保持 K 非奇异
    for tag, xy, pc, bs in (
        ("A_interior", (0.50, -0.30), False, False),
        ("B_on_edge", (0.0, 0.0), False, False),
        ("C_on_vertex", (1.0, 1.0), False, False),
        ("D_vertex_point_channel", (1.0, 1.0), True, False),
        ("E_interior_bothSide", (0.50, -0.30), False, True),
        ("F_edge_point_channel", (0.0, 0.0), True, False),
    ):
        res.append(run(tag, xy, v0=20.0, point_channel=pc, both_side=bs, spring=0.01, n=400))
    (OUT / "t0_analytic.json").write_text(json.dumps(res, indent=2, ensure_ascii=False))
    print("written", OUT / "t0_analytic.json")


if __name__ == "__main__":
    main()
