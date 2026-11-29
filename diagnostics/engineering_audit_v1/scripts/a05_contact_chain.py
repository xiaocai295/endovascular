"""A05: 最小物理组件实验 —— Sphere/Triangle 接触 → LCP → 机械修正。

目的（不涉及导航、不做参数扫描）：
  1. 验证当 LocalMinDistance 生成接触时，LCP 是否把穿透修正到 gap=contactDistance；
  2. 验证“三角面顶点投影在面外”时是否完全不生成接触（几何盲区）；
  3. 验证“球心越过三角面平面”后 bothSide=False 是否丢失接触、bothSide=True 是否可恢复。

场景：静态三角面（法向 +Z）+ 单个球（Vec3 DOF，无外力），球初始放在给定间隙，
      走若干子步后测量“球面到三角面真最近点的实体间隙”。无外力时只有单边约束
      会把穿透球推回 gap>=contactDistance，因此位置变化就是接触是否生效的直接证据。
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parents[1] / "results"
OUT.mkdir(parents=True, exist_ok=True)
TMP = Path("/tmp/a05_component")
TMP.mkdir(parents=True, exist_ok=True)

R = 0.1015
CD = 0.02
ALARM = 0.5
DT = 0.003
STEPS = 400


def write_obj(path, verts, tris):
    with open(path, "w") as f:
        for v in verts:
            f.write(f"v {v[0]:.9f} {v[1]:.9f} {v[2]:.9f}\n")
        for t in tris:
            f.write(f"f {t[0]+1} {t[1]+1} {t[2]+1}\n")


def tri_closest(P, A, B, C):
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


def true_gap(P):
    """到整个网格真最近点的实体间隙（网格为 z=0 平面上的三角面）。"""
    return float(P[2]) - R


def build_case(name, pattern, both_side, sphere_xyz):
    import Sofa
    import SofaRuntime

    root = Sofa.Core.Node("root")
    root.gravity = [0.0, 0.0, 0.0]
    root.dt = DT

    root.addObject("RequiredPlugin", pluginName="""BeamAdapter
Sofa.Component.AnimationLoop
Sofa.Component.Collision.Detection.Algorithm
Sofa.Component.Collision.Detection.Intersection
Sofa.Component.Collision.Geometry
Sofa.Component.Collision.Response.Contact
Sofa.Component.LinearSolver.Direct
Sofa.Component.IO.Mesh
Sofa.Component.ODESolver.Backward
Sofa.Component.Constraint.Lagrangian.Correction
Sofa.Component.Constraint.Lagrangian.Solver
Sofa.Component.Topology.Mapping
Sofa.Component.StateContainer""")

    root.addObject("FreeMotionAnimationLoop")
    root.addObject("DefaultPipeline", draw="0", depth="6", verbose="0")
    root.addObject("BruteForceBroadPhase")
    root.addObject("BVHNarrowPhase")
    root.addObject("LocalMinDistance", contactDistance=CD, alarmDistance=ALARM,
                   angleCone=0.02, name="lmd")
    root.addObject("DefaultContactManager", response="FrictionContactConstraint")
    root.addObject("LCPConstraintSolver", mu=0.1, tolerance=1e-4, maxIt=3000,
                   name="LCP", build_lcp=False)

    # ---- 静态血管面 ----
    # 2x2 三角面，中心有一个共享顶点（用于顶点盲区 A/B）
    V = [-1.0, -1.0, 0.0,
          1.0, -1.0, 0.0,
          1.0,  1.0, 0.0,
         -1.0,  1.0, 0.0,
          0.0,  0.0, 0.0]
    if pattern == "grid":
        T = [[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]]
    else:
        T = [[0, 1, 2], [0, 2, 3]]
    obj_path = TMP / f"{name}.obj"
    write_obj(obj_path, np.asarray(V).reshape(-1, 3), T)

    vessel = root.addChild("vessel")
    vessel.addObject("MeshObjLoader", filename=str(obj_path), flipNormals=False, name="loader")
    vessel.addObject("MeshTopology", position="@loader.position", triangles="@loader.triangles")
    vessel.addObject("MechanicalObject", name="dofs", src="@loader")
    vessel.addObject("TriangleCollisionModel", moving=False, simulated=False,
                     bothSide=both_side, name="tri")

    # ---- 单个碰撞球 ----
    sph = root.addChild("sphere")
    sph.addObject("EulerImplicitSolver", rayleighStiffness=0.1, rayleighMass=0.1)
    # CGLinearSolver 是 GraphScattered 模板，不能与 LinearSolverConstraintCorrection 组合；
    # Vec3 约束需要 SparseLDLSolver（直接法）。
    sph.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
    sph.addObject("MechanicalObject", name="dofs", template="Vec3d",
                  position=[list(map(float, sphere_xyz))], velocity=[0.0, 0.0, 0.0])
    # 需要一个非奇异刚度矩阵；用弱弹簧把球拉回初始位置，接触约束与弹簧共同决定平衡点。
    sph.addObject("RestShapeSpringsForceField", points=[0], stiffness=1.0,
                  angularStiffness=0.0)
    sph.addObject("SphereCollisionModel", listRadius=[R], proximity=0.0, group=1,
                  name="ball")
    sph.addObject("LinearSolverConstraintCorrection")

    Sofa.Simulation.init(root)

    P0 = np.asarray(sph.dofs.position.value[0], float)
    g0 = true_gap(P0)
    traj = []
    for _ in range(STEPS):
        Sofa.Simulation.animate(root, DT)
        P = np.asarray(sph.dofs.position.value[0], float)
        traj.append([float(P[0]), float(P[1]), float(P[2]), true_gap(P)])
    P1 = np.asarray(sph.dofs.position.value[0], float)
    g1 = true_gap(P1)
    Sofa.Simulation.unload(root)
    return {"case": name, "pattern": pattern, "both_side": both_side,
            "p0": P0.tolist(), "gap0": g0, "p1": P1.tolist(), "gap1": g1,
            "delta_gap": g1 - g0, "traj": traj}


def main():
    import SofaRuntime
    SofaRuntime.importPlugin("Sofa.Component.AnimationLoop")
    SofaRuntime.importPlugin("Sofa.Component.Collision.Detection.Algorithm")
    SofaRuntime.importPlugin("Sofa.Component.Collision.Detection.Intersection")
    SofaRuntime.importPlugin("Sofa.Component.Collision.Geometry")
    SofaRuntime.importPlugin("Sofa.Component.Collision.Response.Contact")
    SofaRuntime.importPlugin("Sofa.Component.Constraint.Lagrangian.Correction")
    SofaRuntime.importPlugin("Sofa.Component.Constraint.Lagrangian.Solver")
    SofaRuntime.importPlugin("Sofa.Component.LinearSolver.Direct")
    SofaRuntime.importPlugin("Sofa.Component.ODESolver.Backward")
    SofaRuntime.importPlugin("Sofa.Component.IO.Mesh")
    SofaRuntime.importPlugin("Sofa.Component.Topology.Mapping")
    SofaRuntime.importPlugin("Sofa.Component.StateContainer")

    cases = []
    # 1/2 面内接触：轻穿透（球心仍在平面正向一侧）
    cases.append(("C1_inner_gap-0.05_bothSideFalse", "quad", False, [0.0, 0.0, R - 0.05]))
    cases.append(("C2_inner_gap-0.05_bothSideTrue", "quad", True, [0.0, 0.0, R - 0.05]))
    # 3/4 面内接触：球心已越过平面
    cases.append(("C3_crossed_gap-0.15_bothSideFalse", "quad", False, [0.0, 0.0, R - 0.15]))
    cases.append(("C4_crossed_gap-0.15_bothSideTrue", "quad", True, [0.0, 0.0, R - 0.15]))
    # 5/6 顶点正上方（网格中心共享顶点在 (0,0,0) 投影内）
    cases.append(("C5_vertex_gap-0.01_bothSideFalse", "grid", False, [0.0, 0.0, R - 0.01]))
    cases.append(("C6_vertex_gap-0.01_bothSideTrue", "grid", True, [0.0, 0.0, R - 0.01]))
    # 7 对照：面内但 gap 恰好在 contactDistance 附近（应无接触/几乎不动）
    cases.append(("C7_inner_gap+0.03_bothSideFalse", "quad", False, [0.0, 0.0, R + 0.03]))

    out = []
    for (name, pat, bs, p) in cases:
        try:
            r = build_case(name, pat, bs, p)
        except Exception as e:  # 记录失败而不是中断
            import traceback
            r = {"case": name, "error": f"{type(e).__name__}: {e}",
                 "trace": traceback.format_exc()[-800:]}
        out.append(r)
        if "error" in r:
            print(f"{name}: ERROR {r['error']}")
        else:
            print(f"{name}: gap {r['gap0']:+.5f} -> {r['gap1']:+.5f}  "
                  f"(Δg={r['delta_gap']:+.5f})  p1={np.round(r['p1'],5)}")

    (OUT / "a05_contact_chain.json").write_text(json.dumps(out, indent=2, ensure_ascii=False))
    print("written", OUT / "a05_contact_chain.json")


if __name__ == "__main__":
    main()
