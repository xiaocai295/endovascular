"""最小冒烟：构建腹主动脉双器械场景并走 3 步。"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, "/data1/wangtao/lerobot_training/endovascular/diagnostics/branch37_scripted_feasibility")

from scene_aorta import make_scene
import diag_lib as L

path_file = os.path.join(HERE, "aorta_path.npy")
t0 = time.time()
inter = make_scene(path_file, seed=0)
print("build+reset: %.1f s" % (time.time() - t0))

st = L.read_state(inter, with_internals=False)
tip, d, bend, axis = L.tip_frame(st["dof"])
print("dof", st["dof"].shape, "ins", np.round(st["ins"], 3), "rot", np.round(st["rot"], 3))
print("tip", np.round(tip, 2), "dir", np.round(d, 3), "bend_deg %.1f" % np.degrees(bend))
print("vessel mesh", inter.vessel_tree.mesh_path)
print("branches", len(inter.vessel_tree.branches))

for i in range(3):
    t = time.time()
    inter.step(np.array([[5.0, 0.0], [0.0, 0.0]]))
    dt = time.time() - t
    st = L.read_state(inter, with_internals=False)
    tip, d, bend, axis = L.tip_frame(st["dof"])
    print("step %d: %.1f s  ins %s  tip %s  bend %.1f"
          % (i, dt, np.round(st["ins"], 2), np.round(tip, 2), np.degrees(bend)))
