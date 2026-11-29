"""性能剖析：分离 SOFA animate / Python 分布 / 安全检查的耗时。"""
import os, sys, time
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scene import build_scene

t0 = time.time()
b = build_scene("simplified_research_v1", "simplified_sphere_line_v1", True, seed=0)
print("build+reset", round(time.time() - t0, 2), flush=True)
sim = b.sim
act = np.array([[5.0, 0.0]])

for k in range(6):
    t_dist = t_anim = t_after = 0.0
    t = time.time()
    sim._instruments_combined.m_ircontroller.xtip = [
        float(sim._instruments_combined.m_ircontroller.xtip.value[0]) + 5.0 * sim.dt_simulation]
    t_dist = time.time() - t
    t = time.time(); sim._compute_python_distribution(); t_dist = time.time() - t
    t = time.time(); sim._sofa.Simulation.animate(sim.root, sim.dt_simulation); t_anim = time.time() - t
    t = time.time(); sim._after_substep(); t_after = time.time() - t
    tip = np.array(sim._instruments_combined.DOFs.position.value)[-1][:3]
    print(f"k={k} dist={t_dist*1e3:.1f}ms anim={t_anim*1e3:.1f}ms after={t_after*1e3:.1f}ms "
          f"tip={np.round(tip,2)} gap={sim._safety_trace[-1].get('min_surface_gap')}"
          f" contacts={sim._contact_listener.getNumberOfContacts()}"
          f" line={sim._line_contact_listener.getNumberOfContacts()}"
          f" ls={sim._vessel_line_sphere_listener.getNumberOfContacts()}", flush=True)
