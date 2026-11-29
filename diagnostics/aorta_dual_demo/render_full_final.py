"""最终版：完整 321 步真实双器械运行，全景 + 5x 器械 + 动态导管尖。"""
import os

import cv2
import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "full_final_frames")
os.makedirs(OUT, exist_ok=True)

X = 5.0
R_WIRE, R_CATH = 0.1525 * X, 0.45 * X
N_ACTIVE = 273

z = np.load(os.path.join(HERE, "run_full/full.npz"))
dofs, ins, path = z["dof"], z["ins"], z["path"]
T = len(dofs)
GOAL = path[-1]


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


s_path = arc(path)


def project(q):
    a, ab = path[:-1], path[1:] - path[:-1]
    t = np.clip(((q[None] - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0, 1)
    d = np.linalg.norm(q[None] - (a + t[:, None] * ab), axis=1)
    return float(d.min())


m = pv.read(os.path.join(HERE, "aorta_collision_flipped.stl"))
cam = [(0, 650, -250), (-20, 5, -280), (0, 0, 1)]
pl = pv.Plotter(off_screen=True, window_size=(900, 1290))
pl.set_background("#0b0d10")
pl.add_mesh(m, color="#9aa0a8", opacity=0.28, smooth_shading=True)
pl.add_points(np.array([GOAL]), color="#19d3c5", point_size=14,
              render_points_as_spheres=True)
pl.camera_position = cam
pl.camera.view_angle = 45
pl.camera.clipping_range = (1.0, 2000.0)
pl.add_text("aorta | real dual-instrument run (321 steps)", position="upper_left",
            font_size=13, color="#7fb3ff")
pl.add_text("display diameter x5 (wire 0.203/0.305 mm, catheter 0.50/0.90 mm)",
            position="lower_left", font_size=9, color="#7a8494")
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
    if len(pts) > 180:
        pts = pts[np.linspace(0, len(pts) - 1, 180).astype(int)]
    old[key] = pl.add_mesh(pv.lines_from_points(pts).tube(radius=r, n_sides=12),
                           color=color, opacity=opacity, lighting=False)


OFF = np.array([0.031, 0.998, 0.046]) * 0.45
for step in range(T):
    d_all = dofs[step][:N_ACTIVE]
    iw, ic = float(ins[step][0]), float(ins[step][1])
    lag = iw - ic
    cum = arc(d_all)
    n_ins = int(min(np.searchsorted(cum, iw), len(d_all) - 1))
    d = d_all[:n_ins + 1]
    k_cath = 0 if lag <= 1e-6 else int(min(np.searchsorted(cum[:n_ins + 1], lag), n_ins))
    cath = d[k_cath:]

    set_tube("halo", cath, R_CATH * 1.25, "#e8eef7", 0.12)
    set_tube("cath", cath, R_CATH, "#2f6fd0", 0.30)
    set_tube("wire", d + OFF, R_WIRE, "#ff9a2a", 1.0)
    if "tip" in old:
        pl.remove_actor(old.pop("tip"))
    old["tip"] = pl.add_mesh(pv.Sphere(center=d[0], radius=R_WIRE * 1.05),
                             color="#ff2d2d", lighting=False)
    pl.render()
    img = pl.screenshot(return_img=True)
    bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    dist = float(np.linalg.norm(d[0] - GOAL))
    dev = project(d[0])
    cv2.putText(bgr, "step %3d   tip->tgt %5.1f mm   dev %4.2f mm   lag %4.1f mm"
                % (step, dist, dev, lag),
                (14, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (225, 232, 240), 1, cv2.LINE_AA)
    cv2.imwrite(os.path.join(OUT, "frame_%04d.png" % step), bgr)
    if step % 20 == 0:
        print("step", step, "dist %.1f dev %.2f lag %.1f" % (dist, dev, lag), flush=True)

pl.close()
print("done", OUT, T)
