"""A09: 在**已确认可用的生产 SOFA 场景**里注入一个刚性探针球，验证接触链路。

目的：
  1. 定位为什么独立最小场景（.scn / 纯 Python）始终 0 接触；
  2. 得到 T0/T1/T2 可复用的、确实会产生接触的宿主场景。

做法：用 candidate_env 的 build_scene 建生产场景（根节点组件与历史运行一致），
在场景里追加一个 Vec3 刚性点 + SphereCollisionModel，放在已插入导丝的
管腔中点上，施加恒定侧向力把它压向血管壁，观察是否被约束住。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ENDO = Path(__file__).resolve().parents[4]
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for p in (str(CAND), str(ENDO / "repositories/stEVE"), str(ENDO / "repositories/stEVE_bench")):
    if p not in sys.path:
        sys.path.insert(0, p)

OUT = Path(__file__).resolve().parents[1] / "results"


def main():
    from scene import build_scene
    import Sofa
    import SofaRuntime
    for p in ("Sofa.Component.AnimationLoop", "Sofa.Component.Collision.Detection.Algorithm",
              "Sofa.Component.Collision.Detection.Intersection",
              "Sofa.Component.Collision.Response.Contact", "Sofa.Component.Collision.Geometry",
              "Sofa.Component.Constraint.Lagrangian.Correction",
              "Sofa.Component.Constraint.Lagrangian.Solver", "Sofa.Component.LinearSolver.Direct",
              "Sofa.Component.ODESolver.Backward", "Sofa.Component.IO.Mesh",
              "Sofa.Component.Topology.Mapping", "Sofa.Component.StateContainer",
              "Sofa.Component.Mass", "Sofa.Component.SolidMechanics.Spring",
              "Sofa.Component.MechanicalLoad"):
        SofaRuntime.importPlugin(p)

    b = build_scene("simplified_research_v1", "simplified_sphere_line_v1", wire_only=True,
                    seed=0, tol_mm=0.02, require_curve_bound=False, safety_step_mm=0.04)
    sim, root = b.sim, b.sim.root
    ctrl = sim._instruments_combined.m_ircontroller
    ctrl.xtip.value = [30.0]
    Sofa.Simulation.reset(root)
    for _ in range(6):
        Sofa.Simulation.animate(root, 0.003)

    dofs = sim._instruments_combined.DOFs
    pos = np.asarray(dofs.position.value)
    # 取已插入段中部的一个节点（位置在管腔内）
    k = max(1, int(0.5 * (len(pos) - 1)))
    p0 = pos[::-1][k][:3].copy()
    print("probe anchor (lumen):", np.round(p0, 4))

    probe = root.addChild("probe")
    probe.addObject("EulerImplicitSolver", rayleighStiffness=0.2, rayleighMass=0.5)
    probe.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
    mo = probe.addObject("MechanicalObject", name="dofs", template="Vec3d",
                         position=[list(map(float, p0))], velocity=[[0.0, 0.0, 0.0]])
    probe.addObject("UniformMass", totalMass=0.001)
    ball = probe.addObject("SphereCollisionModel", name="ball",
                           listRadius=[0.1015], proximity=0.0, group=1)
    probe.addObject("LinearSolverConstraintCorrection", name="cc")
    rc = probe.addObject("ConstantForceField", indices=[0], totalForce=[0.0, 0.0, 0.0],
                         name="push")
    lst = root.addObject("ContactListener", name="probe_vs_vessel",
                         collisionModel1=sim._vessel_object.vessel_triangles.getLinkPath(),
                         collisionModel2=ball.getLinkPath())
    Sofa.Simulation.init(probe)

    # 恒定侧向力：0.02 N（=20 mN，足以在极软梁/点上产生明显位移）
    rc.totalForce.value = [0.0, 0.02, 0.0]
    traj = []
    for i in range(80):
        Sofa.Simulation.animate(root, 0.003)
        p = np.asarray(mo.position.value[0], float)
        traj.append(p.tolist())
        if i % 10 == 0:
            print(i, "pos", np.round(p, 4), "contacts", len(lst.getContactPoints()))
    traj = np.asarray(traj)
    disp = float(np.linalg.norm(traj[-1] - p0))
    out = {
        "anchor": p0.tolist(),
        "n_substeps": int(len(traj)),
        "final_pos": traj[-1].tolist(),
        "displacement_mm": disp,
        "n_contacts_last": len(lst.getContactPoints()),
        "traj": traj[::5].tolist(),
    }
    print(json.dumps({k: v for k, v in out.items() if k != "traj"}, indent=2, ensure_ascii=False))
    (OUT / "a09_probe_in_production.json").write_text(json.dumps(out, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
