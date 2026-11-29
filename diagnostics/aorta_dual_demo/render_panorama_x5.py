"""腹主动脉全景：真实双器械 DOF，器械直径 5x 显示，暗背景 + 半透明血管。"""
import os
import sys

import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "panorama_frames")
os.makedirs(OUT, exist_ok=True)

X = 5.0
R_WIRE = 0.1525 * X   # 近端导丝半径 0.305/2
R_CATH = 0.45 * X     # 近端导管半径 0.90/2
N_ACTIVE, CATH_TIP = 273, 29

z = np.load(os.path.join(HERE, "run_full/full.npz"))
dofs, ins, path = z["dof"], z["ins"], z["path"]
T = len(dofs)
GOAL = path[-1]

m = pv.read(os.path.join(HERE, "aorta_collision_flipped.stl"))
cam = [(0, 650, -250), (-20, 5, -280), (0, 0, 1)]

pl = pv.Plotter(off_screen=True, window_size=(600, 860))
pl.set_background("#0b0d10")
pl.add_mesh(m, color="#9aa0a8", opacity=0.30, smooth_shading=True)
pl.add_points(np.array([GOAL]), color="#19d3c5", point_size=12,
              render_points_as_spheres=True)
pl.camera_position = cam
pl.camera.view_angle = 45
pl.camera.clipping_range = (1.0, 2000.0)
pl.add_text("aorta  |  real dual-instrument run", position="upper_left",
            font_size=11, color="#7fb3ff")
pl.add_text("display diameter x%.0f  (wire 0.203/0.305 mm, catheter 0.50/0.90 mm)"
            % X, position="lower_left", font_size=8, color="#7a8494")
pl.show(auto_close=False)

old = {}


def set_tube(key, pts, r, color, opacity=1.0):
    if key in old:
        pl.remove_actor(old[key])
        old.pop(key)
    if len(pts) < 2:
        return
    keep = [0]
    for i in range(1, len(pts)):
        if np.linalg.norm(pts[i] - pts[keep[-1]]) > 1e-6:
            keep.append(i)
    pts = pts[keep]
    if len(pts) < 2:
        return
    if len(pts) > 160:
        pts = pts[np.linspace(0, len(pts) - 1, 160).astype(int)]
    tube = pv.lines_from_points(pts).tube(radius=r, n_sides=12)
    old[key] = pl.add_mesh(tube, color=color, opacity=opacity, lighting=False)


FR = 60
steps = np.linspace(0, T - 1, FR).astype(int)
for f, step in enumerate(steps):
    d = dofs[step][:N_ACTIVE]
    wire = d + np.array([0.031, 0.998, 0.046]) * 1.0
    cath = d[CATH_TIP:]
    set_tube("halo", cath, R_CATH * 1.25, "#e8eef7", 0.12)
    set_tube("cath", cath, R_CATH, "#2f6fd0", 0.25)
    set_tube("wire", wire, R_WIRE, "#ff9a2a", 1.0)
    if "tip" in old:
        pl.remove_actor(old.pop("tip"))
    old["tip"] = pl.add_mesh(pv.Cube(center=d[0], x_length=8.0,
                                     y_length=8.0, z_length=8.0),
                             color="#ff2d2d")
    pl.render()
    pl.screenshot(os.path.join(OUT, "frame_%04d.png" % f))

pl.close()
print("done", OUT, FR)
