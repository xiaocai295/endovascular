"""单导丝髂动脉→弓上分支：细黄线渲染。"""
import os

import cv2
import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.join(HERE, "run_single_iliac_full")
OUT = os.path.join(HERE, "single_iliac_frames")
os.makedirs(OUT, exist_ok=True)

z = np.load(os.path.join(RUN, "single_iliac.npz"))
dofs, ins, path = z["dof"], z["ins"], z["path"]
T = len(dofs)
GOAL = path[-1]


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def project(q):
    a, ab = path[:-1], path[1:] - path[:-1]
    t = np.clip(((q[None] - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0, 1)
    d = np.linalg.norm(q[None] - (a + t[:, None] * ab), axis=1)
    return float(d.min())


m = pv.read(os.path.join(HERE, "aorta_collision_flipped.stl"))
cam = [(0, 650, -300), (0, 5, -300), (0, 0, 1)]
pl = pv.Plotter(off_screen=True, window_size=(700, 1000))
pl.set_background("#050506")
pl.add_mesh(m, color="#9aa0a8", opacity=0.30, smooth_shading=True)
pl.add_points(np.array([GOAL]), color="#19d3c5", point_size=12,
              render_points_as_spheres=True)
pl.camera_position = cam
pl.camera.view_angle = 45
pl.camera.clipping_range = (1.0, 2000.0)
pl.add_text("aorta | single guidewire  iliac -> supra-aortic branch",
            position="upper_left", font_size=11, color="#e8c15a")
pl.show(auto_close=False)

old = {}
for step in range(T):
    d_all = dofs[step]
    iw = float(ins[step][0])
    cum = arc(d_all)
    n_ins = int(min(np.searchsorted(cum, iw), len(d_all) - 1))
    d = d_all[:n_ins + 1]
    if len(d) < 2:
        continue
    if "wire" in old:
        pl.remove_actor(old.pop("wire"))
    pts = d[:: max(1, len(d) // 220)]
    old["wire"] = pl.add_mesh(pv.lines_from_points(pts), color="#ffd21a",
                              line_width=3, lighting=False)
    if "tip" in old:
        pl.remove_actor(old.pop("tip"))
    old["tip"] = pl.add_mesh(pv.Sphere(center=d[0], radius=1.2),
                             color="#ff2020", lighting=False)
    pl.render()
    img = pl.screenshot(return_img=True)
    bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    dist = float(np.linalg.norm(d[0] - GOAL))
    dev = project(d[0])
    cv2.putText(bgr, "step %3d   tip->tgt %5.1f mm   dev %4.2f mm" % (step, dist, dev),
                (14, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 235, 240), 1, cv2.LINE_AA)
    cv2.imwrite(os.path.join(OUT, "frame_%04d.png" % step), bgr)
    if step % 40 == 0:
        print("step", step, "dist %.1f dev %.2f" % (dist, dev), flush=True)

pl.close()
print("done", OUT, T)
