import os, sys
os.environ.setdefault("DISPLAY", ":99")
sys.path.insert(0, "diagnostics/cadfr_physical_validation_v2/scripts")
sys.path.insert(0, "diagnostics/brain_navigation_physical_baseline/candidate_env")
import numpy as np
from scene_v2 import build_scene, scene_paths

sp = scene_paths(verify=True)
sc = build_scene("simplified_research_v1", "simplified_sphere_line_v1", True, seed=0, tol_mm=0.02,
                 insertion_point=sp["insertion_mm"], insertion_direction=sp["insertion_direction"])
sim = sc.sim
for _ in range(4):
    sim.step(np.array([[15.0, 0.0]]), 1.0 / 7.5)
dofs = np.asarray(sim._instruments_combined.DOFs.position.value, float)
print("dofs shape", dofs.shape)
tip = np.asarray(sim.instrument_tips()[0]["tip_pos_mm"], float)
S = np.asarray(sp["insertion_mm"], float)
print("tip", np.round(tip, 2).tolist(), "|tip-S|", round(float(np.linalg.norm(tip - S)), 2),
      "xtip", sim.inserted_lengths)
L = float(sim._radius_profiles[0].length)
print("L", L)
for name, arr in (("raw", dofs), ("reversed", dofs[::-1])):
    pos, ms = sim._kinematics.curve_samples(0, 0.0, L, arr, 400)
    pos = np.asarray(pos, float)
    if pos.shape[0] < 5:
        print(name, "no samples")
        continue
    spread = float(np.linalg.norm(pos.max(0) - pos.min(0)))
    dtip = float(np.min(np.linalg.norm(pos - tip, axis=1)))
    dS = float(np.min(np.linalg.norm(pos - S, axis=1)))
    arc = float(np.sum(np.linalg.norm(np.diff(pos, axis=0), axis=1)))
    print(f"{name}: n={len(pos)} bbox_spread={spread:.2f} arc={arc:.2f} "
          f"min|tip|={dtip:.3f} min|S|={dS:.3f}")
    print("   first", np.round(pos[0], 2).tolist(), "last", np.round(pos[-1], 2).tolist())
sim.close()
