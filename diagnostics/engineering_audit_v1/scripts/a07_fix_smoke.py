"""A07: 修复后集成烟测（不导航）。

只验证工程层面的三件事：
  1. validate_pairing 能拒绝 mirage_marathon_v1 + sphere_line 的错误配对；
  2. 场景能构建，vessel_points 存在且元素数 = 碰撞网格顶点数；
  3. 推进若干子步不崩溃、不触发 SimError、无 NaN，并记录单步墙钟时间。
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
ENDO = HERE.parents[3]
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for p in (str(CAND), str(ENDO / "repositories/stEVE"), str(ENDO / "repositories/stEVE_bench")):
    if p not in sys.path:
        sys.path.insert(0, p)

OUT = HERE.parents[1] / "results"
OUT.mkdir(parents=True, exist_ok=True)


def check_pairing():
    from eve_bench.device_profile import validate_pairing, DeviceProfileError
    res = {}
    try:
        validate_pairing("mirage_marathon_v1", "simplified_sphere_line_v1")
        res["mirage_sphere"] = "ACCEPTED (unexpected)"
    except DeviceProfileError as e:
        res["mirage_sphere"] = "rejected: " + str(e).splitlines()[0]
    try:
        phy, dev = validate_pairing("simplified_research_v1", "simplified_sphere_line_v1")
        res["simplified_sphere"] = f"accepted model={phy['collision_model']} cd={phy['contact_distance_mm']}"
    except Exception as e:
        res["simplified_sphere"] = f"REJECTED (unexpected): {e}"
    return res


def smoke(n_steps=8, xtip=10.0):
    # 必须先 import scene/sofabeamadapter（它们在 import 时把本地 C++ 插件目录写进
    # SOFA_PLUGIN_PATH）；先 importPlugin 会让插件管理器缓存不含 DiagBeamMapping 的路径。
    from scene import build_scene
    import Sofa
    import SofaRuntime
    for p in ("Sofa.Component.AnimationLoop", "Sofa.Component.Collision.Detection.Algorithm",
              "Sofa.Component.Collision.Detection.Intersection",
              "Sofa.Component.Collision.Response.Contact", "Sofa.Component.Collision.Geometry",
              "Sofa.Component.Constraint.Lagrangian.Correction",
              "Sofa.Component.Constraint.Lagrangian.Solver", "Sofa.Component.LinearSolver.Direct",
              "Sofa.Component.ODESolver.Backward", "Sofa.Component.IO.Mesh",
              "Sofa.Component.Topology.Mapping", "Sofa.Component.StateContainer"):
        SofaRuntime.importPlugin(p)

    t0 = time.time()
    built = build_scene("simplified_research_v1", "simplified_sphere_line_v1",
                        wire_only=False, seed=0, tol_mm=0.02,
                        require_curve_bound=False, safety_step_mm=0.04)
    sim, meta = built.sim, built.meta
    build_s = time.time() - t0

    vessel = sim._vessel_object
    objs = {o.getName(): o.getClassName() for o in vessel.objects}
    n_vert = len(np.asarray(sim._vessel_object.dofs.position.value))
    n_tri = int(meta["assets"]["collision_mesh_faces"])
    point_model = None
    for o in vessel.objects:
        if o.getClassName().startswith("PointCollisionModel"):
            point_model = o
    point_present = point_model is not None
    listener = getattr(sim, "_vessel_point_sphere_listener", None)

    # 直接把基端插入量推到 xtip（xtip 是控制器合法输入，不是状态 hack）
    ctrl = sim._instruments_combined.m_ircontroller
    ctrl.xtip.value = [float(xtip), float(xtip)]
    Sofa.Simulation.reset(sim.root)
    times = []
    n_nan = 0
    for i in range(n_steps):
        ts = time.time()
        Sofa.Simulation.animate(sim.root, 0.003)
        dt = time.time() - ts
        pos = np.asarray(sim._instruments_combined.DOFs.position.value)
        if np.any(np.isnan(pos)):
            n_nan += 1
        times.append(dt)
    return {
        "build_seconds": build_s,
        "vessel_objects": objs,
        "n_collision_mesh_vertices": n_vert,
        "n_collision_mesh_triangles": n_tri,
        "vessel_point_model_present": point_present,
        "vessel_point_listener_present": listener is not None,
        "xtip_mm": xtip,
        "n_substeps": n_steps,
        "substep_seconds": times,
        "substep_mean_s": float(np.mean(times)),
        "n_nan": n_nan,
        "simulation_error": bool(sim.simulation_error),
    }


def main():
    report = {"pairing": check_pairing()}
    print("pairing:", json.dumps(report["pairing"], ensure_ascii=False, indent=2))
    try:
        report["smoke"] = smoke()
        print(json.dumps(report["smoke"], ensure_ascii=False, indent=2)[:2500])
    except Exception as e:
        import traceback
        report["smoke"] = {"error": f"{type(e).__name__}: {e}",
                           "trace": traceback.format_exc()[-1500:]}
        print("SMOKE FAILED:", report["smoke"]["error"])
        print(report["smoke"]["trace"])
    (OUT / "a07_fix_smoke.json").write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print("written", OUT / "a07_fix_smoke.json")


if __name__ == "__main__":
    main()
