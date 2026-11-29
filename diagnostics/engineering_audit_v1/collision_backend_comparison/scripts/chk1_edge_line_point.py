"""CHK1：完整 Triangle+Line+Point 配置下面内 / 共享棱内 / 顶点 三类接触的机械验证。

背景：本轮 T0（`t0_analytic.py`）的棱用例**没有启用 LineCollisionModel**，
所以"棱上 0 接触"不能说明 Line 通道失效。本脚本按正式配置（Tri+Line+Point）
重测三类特征，并用**罚函数响应 + 恒定侧向载荷**判定是否被真实约束住
（罚函数是有限刚度力响应，不会像独立 Vec3 探针配 LCP 那样发散）。

判据：
  位移 < 0.02 mm  → 被约束住（接触有效）
  位移 ≈ 0.2 mm   → 无约束（自由位移 = F/k）
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parents[1] / "results"
SCN = Path(__file__).resolve().parents[1] / "scenes"
OUT.mkdir(parents=True, exist_ok=True)
SCN.mkdir(parents=True, exist_ok=True)
R = 0.1015
CD = 0.02
ALARM = 0.5


def write_quad(path, half=1.0):
    V = [(-half, -half, 0.0), (half, -half, 0.0), (half, half, 0.0), (-half, half, 0.0)]
    F = [(1, 2, 3), (1, 3, 4)]
    with open(path, "w") as f:
        for v in V:
            f.write(f"v {v[0]} {v[1]} {v[2]}\n")
        for t in F:
            f.write(f"f {t[0]} {t[1]} {t[2]}\n")


def run(tag, xy, channels=("triangle", "line", "point"), n=400, gap0=0.05,
        force=0.2, kspring=1.0):
    import Sofa
    import SofaRuntime
    for p in ("Sofa.Component.AnimationLoop", "Sofa.Component.Collision.Detection.Algorithm",
              "Sofa.Component.Collision.Detection.Intersection",
              "Sofa.Component.Collision.Response.Contact", "Sofa.Component.Collision.Geometry",
              "Sofa.Component.ODESolver.Backward", "Sofa.Component.LinearSolver.Direct",
              "Sofa.Component.Topology.Container.Constant", "Sofa.Component.IO.Mesh",
              "Sofa.Component.StateContainer", "Sofa.Component.Mass",
              "Sofa.Component.SolidMechanics.Spring", "Sofa.Component.MechanicalLoad"):
        SofaRuntime.importPlugin(p)
    mesh = SCN / "chk1_quad.obj"
    write_quad(mesh)
    root = Sofa.Core.Node("root")
    root.gravity = [0, 0, 0]
    root.dt = 0.003
    root.addObject("DefaultAnimationLoop")
    root.addObject("CollisionPipeline", draw="0", depth="6", verbose="0")
    root.addObject("BruteForceBroadPhase")
    root.addObject("BVHNarrowPhase")
    root.addObject("LocalMinDistance", contactDistance=CD, alarmDistance=ALARM,
                   angleCone=0.02, name="intersection")
    root.addObject("DefaultContactManager", response="PenalityContactForceField")
    ves = root.addChild("vessel")
    ves.addObject("MeshObjLoader", filename=str(mesh), flipNormals=False, name="meshLoader")
    ves.addObject("MeshTopology", position="@meshLoader.position",
                  triangles="@meshLoader.triangles")
    ves.addObject("MechanicalObject", name="dofs", src="@meshLoader")
    tm = ves.addObject("TriangleCollisionModel", moving=False, simulated=False,
                       bothSide=False, name="vessel_triangles")
    if "line" in channels:
        ves.addObject("LineCollisionModel", moving=False, simulated=False, name="vessel_lines")
    if "point" in channels:
        ves.addObject("PointCollisionModel", moving=False, simulated=False, name="vessel_points")
    pr = root.addChild("probe")
    pr.addObject("EulerImplicitSolver", rayleighStiffness=0.5, rayleighMass=0.5)
    pr.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
    mo = pr.addObject("MechanicalObject", name="dofs", template="Vec3d",
                      position=[[float(xy[0]), float(xy[1]), R + gap0]],
                      velocity=[[0.0, 0.0, 0.0]])
    pr.addObject("UniformMass", totalMass=1e-4)
    pr.addObject("RestShapeSpringsForceField", points=[0], stiffness=float(kspring),
                 angularStiffness=0.0)
    ball = pr.addObject("SphereCollisionModel", name="ball", listRadius=[R],
                        proximity=0.0, group=1)
    rc = pr.addObject("ConstantForceField", indices=[0], totalForce=[0.0, 0.0, 0.0],
                      name="push")
    root.addObject("ContactListener", name="cl", collisionModel1=tm.getLinkPath(),
                   collisionModel2=ball.getLinkPath())
    Sofa.Simulation.init(root)
    rc.totalForce.value = [0.0, 0.0, -float(force)]
    zs, con = [], []
    for _ in range(n):
        Sofa.Simulation.animate(root, 0.003)
        zs.append(float(np.asarray(mo.position.value[0], float)[2]))
        con.append(len(root.getObject("cl").getContactPoints()))
    Sofa.Simulation.unload(root)
    disp = (R + gap0) - zs[-1]
    res = {"tag": tag, "xy": list(xy), "channels": list(channels),
           "gap0_mm": gap0, "free_travel_mm": force / kspring,
           "final_z": zs[-1], "final_gap_mm": zs[-1] - R,
           "displacement_mm": disp, "min_gap_mm": min(zs) - R,
           "max_contacts": int(max(con)),
           "bounded": bool(disp < 0.02)}
    print(json.dumps(res, ensure_ascii=False))
    return res


def main():
    res = []
    for tag, xy in (("interior", (0.50, -0.30)),
                    ("shared_edge_midpoint", (0.0, 0.0)),
                    ("vertex", (1.0, 1.0))):
        res.append(run(tag, xy))
    # 对照：仅三角形（复现上一轮"棱上无接触"）
    res.append(run("shared_edge_triangle_only", (0.0, 0.0), channels=("triangle",)))
    (OUT / "chk1_edge_line_point.json").write_text(
        json.dumps(res, indent=2, ensure_ascii=False))
    print("written", OUT / "chk1_edge_line_point.json")


if __name__ == "__main__":
    main()
