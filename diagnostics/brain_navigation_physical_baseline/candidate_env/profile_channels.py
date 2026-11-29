"""剖析：定位 0.75 s/子步的来源（血管 Line 通道 / 球数量 / BVH）。"""
import os, sys, time
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scene import build_scene


def step_n(sim, n=5, label=""):
    for k in range(n):
        sim._instruments_combined.m_ircontroller.xtip = [
            float(sim._instruments_combined.m_ircontroller.xtip.value[0]) + 5.0 * sim.dt_simulation]
        sim._compute_python_distribution()
        t = time.time()
        sim._sofa.Simulation.animate(sim.root, sim.dt_simulation)
        dt = time.time() - t
        sim._after_substep()
    print(f"{label}: anim={dt*1e3:.0f} ms/substep "
          f"contacts={sim._contact_listener.getNumberOfContacts()}", flush=True)


b = build_scene("simplified_research_v1", "simplified_sphere_line_v1", True, seed=0)
sim = b.sim
step_n(sim, 3, "baseline(3002 spheres, vessel tri+line)")

# a) 关闭血管 line 通道
for obj in sim._vessel_object.objects:
    if obj.getClassName().startswith("LineCollisionModel"):
        obj.activated = False
        print("vessel line model deactivated", flush=True)
step_n(sim, 3, "no vessel line")

# b) 恢复 line，缩小球模型到 602（直接替换 listRadius 长度不可行；改为禁用 sphere 模型）
for obj in sim._vessel_object.objects:
    if obj.getClassName().startswith("LineCollisionModel"):
        obj.activated = True
sim._instruments_combined.CollisionModel.instrument_spheres.activated = False
step_n(sim, 3, "no sphere model (line only)")

sim._instruments_combined.CollisionModel.instrument_spheres.activated = True
sim._instruments_combined.CollisionModel.instrument_lines.activated = False
step_n(sim, 3, "sphere only (no instrument line)")

sim._instruments_combined.CollisionModel.instrument_lines.activated = True
# c) 关闭所有碰撞
sim._vessel_object.vessel_triangles.activated = False
for obj in sim._vessel_object.objects:
    if obj.getClassName().startswith("LineCollisionModel"):
        obj.activated = False
step_n(sim, 3, "no vessel collision at all")
