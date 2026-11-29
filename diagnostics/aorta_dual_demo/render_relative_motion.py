"""渲染相对运动短演示：全景 + 5x 器械直径 + 阶段/lag 文字。"""
import os
import sys

import cv2
import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "relative_motion_frames")
os.makedirs(OUT, exist_ok=True)

X = 5.0
R_WIRE, R_CATH = 0.1525 * X, 0.45 * X
N_ACTIVE, CATH_TIP = 273, 29

z = np.load(os.path.join(HERE, "relative_motion/relative_motion.npz"))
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
pl.add_text("aorta | independent wire / catheter motion", position="upper_left",
            font_size=10, color="#7fb3ff")
pl.add_text("display diameter x%.0f (wire 0.203/0.305, cath 0.50/0.90 mm)" % X,
            position="lower_left", font_size=8, color="#7a8494")
pl.show(auto_close=False)

old = {}
txt = [None]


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
    old[key] = pl.add_mesh(pv.lines_from_points(pts).tube(radius=r, n_sides=12),
                           color=color, opacity=opacity, lighting=False)


for step in range(T):
    d_all = dofs[step][:N_ACTIVE]
    iw, ic = float(ins[step][0]), float(ins[step][1])
    lag = iw - ic
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(d_all, axis=0), axis=1))])
    n_ins = int(min(np.searchsorted(cum, iw), len(d_all) - 1))
    d = d_all[:n_ins + 1]
    if lag <= 1e-6:
        k_cath = 0
    else:
        k_cath = int(min(np.searchsorted(cum[:n_ins + 1], lag), n_ins))
    cath = d[k_cath:]
    if step < 15:
        phase = "WIRE ONLY"
    elif step < 27:
        phase = "CATHETER CATCH-UP"
    else:
        phase = "BOTH"
    set_tube("halo", cath, R_CATH * 1.25, "#e8eef7", 0.12)
    set_tube("cath", cath, R_CATH, "#2f6fd0", 0.30)
    set_tube("wire", d + np.array([0.031, 0.998, 0.046]) * 0.45, R_WIRE, "#ff9a2a", 1.0)
    if "tip" in old:
        pl.remove_actor(old.pop("tip"))
    old["tip"] = pl.add_mesh(pv.Sphere(center=d[0], radius=R_WIRE * 1.05),
                             color="#ff2d2d", lighting=False)
    pl.render()
    img = pl.screenshot(return_img=True)
    bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    crop = bgr[20:200, 220:380].copy()
    zoom = cv2.resize(crop, (360, 450), interpolation=cv2.INTER_NEAREST)
    bgr[380:830, 220:580] = zoom
    cv2.putText(bgr, "%s   lag %.1f mm   ins_w %.1f / ins_c %.1f"
                % (phase, lag, ins[step][0], ins[step][1]),
                (12, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 230, 240), 1, cv2.LINE_AA)
    cv2.rectangle(bgr, (220, 20), (380, 200), (90, 90, 90), 1)
    cv2.rectangle(bgr, (220, 380), (580, 830), (90, 90, 90), 1)
    for k in range(3):
        cv2.imwrite(os.path.join(OUT, "frame_%04d.png" % (step * 3 + k)), bgr)

pl.close()
print("done", OUT, T * 3)
