"""剖析 2：区分 C++ 半径写入 / 映射 / 接触模型的耗时。"""
import os, sys, time
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scene import build_scene


def step_n(sim, n=3, label=""):
    ts = []
    for k in range(n):
        sim._instruments_combined.m_ircontroller.xtip = [
            float(sim._instruments_combined.m_ircontroller.xtip.value[0]) + 5.0 * sim.dt_simulation]
        t = time.time()
        sim._sofa.Simulation.animate(sim.root, sim.dt_simulation)
        ts.append(time.time() - t)
    print(f"{label}: anim mean={np.mean(ts)*1e3:.0f} ms substeps={np.round(np.array(ts)*1e3,1)}",
          flush=True)


b = build_scene("simplified_research_v1", "simplified_sphere_line_v1", True, seed=0)
sim = b.sim
step_n(sim, 3, "A baseline")

sim._diag_map.enableRadiusUpdate.value = False
step_n(sim, 3, "B radius update off (mapping only)")

# C) 完全去掉碰撞子节点
sim._instruments_combined.CollisionModel.activated = False
step_n(sim, 3, "C collision child deactivated")
