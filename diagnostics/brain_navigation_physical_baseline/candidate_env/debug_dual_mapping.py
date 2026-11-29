"""调试：双器械下 C++ 实际半径 vs 材料坐标解析半径，以及 Python 重建分布差异。"""
import os, sys
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scene import build_scene
from collision_radius import section_radius


def envelope_from_material(profiles, xpl, ids, xtips):
    out = np.zeros(len(xpl))
    for i in range(len(xpl)):
        j = int(ids[i])
        g = float(xpl[i]) + (float(xtips[j]) - profiles[j].length)
        best = None
        for k, p in enumerate(profiles):
            xb = float(xtips[k]) - p.length
            if g >= xb - 1e-9 and g <= float(xtips[k]) + 1e-9:
                r = section_radius(p, g - xb)
                if best is None or r > best:
                    best = r
        if best is None:
            best = section_radius(profiles[j], float(xpl[i]))
        out[i] = best
    return out


b = build_scene("simplified_research_v1", "simplified_sphere_line_v1", False, seed=0)
sim = b.sim
print("profiles", [(p.name, p.length, p.straight_length, p.radius, p.radius_extremity,
                    p.num_edges_collis) for p in sim._radius_profiles])
for k in range(4):
    sim._instruments_combined.m_ircontroller.xtip = [
        float(sim._instruments_combined.m_ircontroller.xtip.value[0]),
        float(sim._instruments_combined.m_ircontroller.xtip.value[1]) + 8.0 * sim.dt_simulation]
    sim._compute_python_distribution()
    sim._sofa.Simulation.animate(sim.root, sim.dt_simulation)
    snap_pre = sim._read_actual_mapping()
    rad = np.asarray(sim._instruments_combined.CollisionModel.instrument_spheres.listRadius.value)
    xpl = np.asarray(snap_pre["xPointList"], float)
    ids = np.asarray(snap_pre["idInstrument"], int)
    xt = np.asarray(snap_pre["xtip"], float)
    act = np.asarray(snap_pre["activated"], bool)
    exp = envelope_from_material(sim._radius_profiles, xpl, ids, xt)
    diff = np.abs(rad - exp)
    py = sim._last_distribution
    print(f"k={k} xtips={np.round(xt,4).tolist()} n={len(xpl)} "
          f"maxdiff_actual_vs_material={diff.max():.3e} argmax={int(np.argmax(diff))} "
          f"n_act={int(act.sum())}")
    if diff.max() > 1e-9:
        idx = np.flatnonzero(diff > 1e-9)
        print("  mismatch idx", idx[:10], "rad", np.round(rad[idx[:10]], 4),
              "exp", np.round(exp[idx[:10]], 4), "xpl", np.round(xpl[idx[:10]], 6),
              "ids", ids[idx[:10]], "active", act[idx[:10]])
        print("  neighbor xpl", np.round(xpl[max(0, idx[0]-3):idx[0]+4], 6),
              "ids", ids[max(0, idx[0]-3):idx[0]+4], "act", act[max(0, idx[0]-3):idx[0]+4])
    print(f"  py n={len(py['x_local'])} max|xpl-py|={np.max(np.abs(xpl-py['x_local'])):.3e} "
          f"id_mismatch={int(np.sum(ids!=py['instrument']))} "
          f"py_active={int(py['active'].sum())}")
    if len(py['x_local']) == len(xpl):
        bad = np.flatnonzero(np.abs(xpl - py['x_local']) > 1e-6)
        if len(bad):
            print("  py xpl mismatch idx", bad[:10], "actual", np.round(xpl[bad[:10]], 6),
                  "py", np.round(py['x_local'][bad[:10]], 6),
                  "py_id", py['instrument'][bad[:10]], "py_active", py['active'][bad[:10]])
    sim._update_properties()
