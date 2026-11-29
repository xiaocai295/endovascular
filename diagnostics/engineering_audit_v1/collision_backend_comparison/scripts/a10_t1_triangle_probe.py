"""A10 / T1：在真实失败位置的**三角网格后端**静态接触对照（探针法）。

宿主：candidate_env 的生产场景（根节点组件与历史运行一致，已确认可产生接触）。
探针：一个 Vec3 刚性点 + SphereCollisionModel(r=0.1015)，锚定在失败前一帧
      导丝尖端位置，用软弹簧 + 恒定力沿"指向最近壁面"方向加载。
      软弹簧保证线性系统非奇异；若接触生效，探针会停在接触皮上。

同时做一次最小场景诊断（MeshTopology 三角面数 / 碰撞模型元素数），
用于定位 a05 独立最小场景 0 接触的原因。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ENDO = Path(__file__).resolve().parents[4]
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for p in (str(CAND), str(ENDO / "repositories/stEVE"), str(ENDO / "repositories/stEVE_bench")):
    if p not in sys.path:
        sys.path.insert(0, p)

OUT = Path(__file__).resolve().parents[1] / "results"
OUT.mkdir(parents=True, exist_ok=True)
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
FRAMES = ENDO / "diagnostics/brain_first_bifurcation_navigation/results/round5_fix_full/failure_frames.npz"
R = 0.1015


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


def nearest(V, F, tree, P):
    cand = tree.query_ball_point(P, 0.8)
    best = (np.inf, None)
    for t in cand:
        tp = V[F[t]]
        cp = cpt(np.asarray(P, float), tp[0], tp[1], tp[2])
        d = float(np.linalg.norm(cp - P))
        if d < best[0]:
            best = (d, int(t))
    return best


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

    V, F = load_obj(MESH)
    tree = cKDTree(V[F].mean(axis=1))
    d0, tri0 = nearest(V, F, tree, np.array([79.53726083, 109.96447016, 35.94227689]))
    cp0 = cpt(np.array([79.53726083, 109.96447016, 35.94227689]), *V[F[tri0]])
    P0 = np.array([79.53726083, 109.96447016, 35.94227689])
    n = (cp0 - P0) / max(np.linalg.norm(cp0 - P0), 1e-12)   # 指向壁面
    print(f"anchor dist={d0:.6f} gap={d0-R:+.6f} toward-wall n={np.round(n,4)}")

    b = build_scene("simplified_research_v1", "simplified_sphere_line_v1", wire_only=True,
                    seed=0, tol_mm=0.02, require_curve_bound=False, safety_step_mm=0.04)
    sim, root = b.sim, b.sim.root

    # 最小场景诊断：生产血管节点的拓扑三角面数
    topo = None
    for o in sim._vessel_object.objects:
        if o.getClassName() == "MeshTopology":
            topo = o
    diag = {}
    try:
        diag["vessel_topology_triangles"] = int(len(topo.triangles.value))
    except Exception as e:
        diag["vessel_topology_triangles"] = f"ERR {e}"
    print("diag:", diag)

    probe = root.addChild("probe")
    probe.addObject("EulerImplicitSolver", rayleighStiffness=0.5, rayleighMass=0.5)
    probe.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
    mo = probe.addObject("MechanicalObject", name="dofs", template="Vec3d",
                         position=[list(map(float, P0))], velocity=[[0.0, 0.0, 0.0]])
    probe.addObject("UniformMass", totalMass=1e-4)
    probe.addObject("RestShapeSpringsForceField", points=[0], stiffness=0.01,
                    angularStiffness=0.0)
    ball = probe.addObject("SphereCollisionModel", name="ball", listRadius=[R],
                           proximity=0.0, group=1)
    probe.addObject("LinearSolverConstraintCorrection", name="cc")
    rc = probe.addObject("ConstantForceField", indices=[0], totalForce=[0.0, 0.0, 0.0], name="push")
    lst = root.addObject("ContactListener", name="probe_vs_vessel",
                         collisionModel1=sim._vessel_object.vessel_triangles.getLinkPath(),
                         collisionModel2=ball.getLinkPath())
    Sofa.Simulation.init(probe)
    rc.totalForce.value = list(map(float, n * 0.01))   # 0.01 N / 0.01 N/mm = 1 mm 自由位移

    traj, gaps, ncon = [], [], []
    for i in range(150):
        Sofa.Simulation.animate(root, 0.003)
        p = np.asarray(mo.position.value[0], float)
        traj.append(p.tolist())
        dd, _ = nearest(V, F, tree, p)
        gaps.append(dd - R)
        ncon.append(len(lst.getContactPoints()))
    traj = np.asarray(traj)
    along = float(np.dot(traj[-1] - P0, n))
    out = {
        "anchor": P0.tolist(), "toward_wall": n.tolist(),
        "anchor_true_gap": float(d0 - R),
        "free_travel_expected_mm": 1.0,
        "final_along_wall_mm": along,
        "final_pos": traj[-1].tolist(),
        "final_true_gap_mm": float(gaps[-1]),
        "min_true_gap_mm": float(np.min(gaps)),
        "max_contacts_seen": int(np.max(ncon)),
        "contacts_last": int(ncon[-1]),
        "gap_series": [float(x) for x in gaps[::5]],
        "diag": diag,
    }
    print(json.dumps({k: v for k, v in out.items() if k != "gap_series"}, indent=2, ensure_ascii=False))
    (OUT / "a10_t1_triangle_probe.json").write_text(json.dumps(out, indent=2, ensure_ascii=False))
    print("written", OUT / "a10_t1_triangle_probe.json")


if __name__ == "__main__":
    main()
