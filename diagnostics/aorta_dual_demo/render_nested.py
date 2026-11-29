"""腹主动脉双器械：示例 demo_branch75_stl 的嵌套风格。

灰色血管 / 半透明蓝色导管 / 导管内橙色虚线导丝 / 出导管口后橙色实线 + 红方块尖端。
"""
import os

import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "video_nested")
os.makedirs(OUT, exist_ok=True)

z = np.load(os.path.join(HERE, "run_full/full.npz"))
dofs, ins, path = z["dof"], z["ins"], z["path"]
T = len(dofs)
N_ACTIVE = 273
CATH_TIP = 29
GOAL = path[-1]


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def point_at(p, s, q):
    q = float(np.clip(q, 0, s[-1]))
    k = min(max(int(np.searchsorted(s, q, side="right") - 1), 0), len(p) - 2)
    t = (q - s[k]) / max(s[k + 1] - s[k], 1e-12)
    return p[k] + t * (p[k + 1] - p[k])


def seg(p, s, a, b):
    a, b = float(np.clip(a, 0, s[-1])), float(np.clip(b, 0, s[-1]))
    if b <= a + 1e-6:
        return np.zeros((0, 3))
    m = (s > a) & (s < b)
    return np.asarray([point_at(p, s, a)] + list(p[m]) + [point_at(p, s, b)])


def project(q, p, s):
    a, ab = p[:-1], p[1:] - p[:-1]
    t = np.clip(((q[None] - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0, 1)
    d = np.linalg.norm(q[None] - (a + t[:, None] * ab), axis=1)
    k = int(np.argmin(d))
    return float(d[k]), float(s[k] + t[k] * (s[k + 1] - s[k]))


def smooth(p, k=5):
    if len(p) < k + 2:
        return p
    ker = np.ones(k) / k
    out = p.copy()
    for j in range(3):
        out[:, j] = np.convolve(p[:, j], ker, mode="same")
        out[:k, j] = p[:k, j]
        out[-k:, j] = p[-k:, j]
    return out


s_path = arc(path)
smooth_path = smooth(path, 7)
s_sm = arc(smooth_path)
arc_t = np.array([project(d[0], path, s_path)[1] for d in dofs])
i_b = int(np.argmax(arc_t >= 206.0))
FR, f_b, f_end = 240, 148, 211

m = pv.read(os.path.join(HERE, "aorta_collision_flipped.stl"))
cam = [(60, 110, -245), (-25, 5, -245), (0, 0, 1)]

pl = pv.Plotter(shape=(1, 2), off_screen=True, window_size=(1200, 860))
pl.set_background("#0b0d10")
for c in range(2):
    pl.subplot(0, c)
    pl.set_background("#0b0d10")
    pl.add_mesh(m, color="#9aa0a8", opacity=0.38, smooth_shading=True)
    pl.add_points(np.array([GOAL]), color="#19d3c5", point_size=14,
                  render_points_as_spheres=True)
    pl.camera_position = cam
    pl.camera.view_angle = 45
    pl.camera.clipping_range = (1.0, 2000.0)

pl.subplot(0, 0)
pl.add_text("aorta  |  reference path (idealized)", position="upper_left",
            font_size=11, color="#7fb3ff")
pl.subplot(0, 1)
pl.add_text("aorta  |  real dual-instrument run", position="upper_left",
            font_size=11, color="#ff8a8a")
pl.subplot(0, 0)
pl.show(auto_close=False)

old = {}


def clear(sub, key):
    if old.get(key) is not None:
        sub.remove_actor(old[key])
        old[key] = None


def add(sub, key, mesh, **kw):
    clear(sub, key)
    old[key] = sub.add_mesh(mesh, **kw)


frames = [int(os.environ["TEST_FRAME"])] if os.environ.get("TEST_FRAME") else range(FR)
txt = {0: None, 1: None}
for f in frames:
    if f <= f_b:
        s_ok = 206.0 * f / max(f_b, 1)
    elif f <= f_end:
        s_ok = 206.0 + (s_sm[-1] - 206.0) * (f - f_b) / max(f_end - f_b, 1)
    else:
        s_ok = s_sm[-1]
    s_cath = max(0.0, s_ok - 40.0)
    w_in_ok = seg(smooth_path, s_sm, 0.0, s_cath)
    w_out_ok = seg(smooth_path, s_sm, s_cath, s_ok)
    c_ok = w_in_ok

    if f <= f_b:
        step = int(round(i_b * f / max(f_b, 1)))
    else:
        step = int(round(i_b + (T - 1 - i_b) * (f - f_b) / max(FR - 1 - f_b, 1)))
    step = min(max(step, 0), T - 1)
    d = dofs[step][:N_ACTIVE]
    w_out_f = d[:CATH_TIP + 1]
    c_f = d[CATH_TIP:]
    w_in_f = c_f

    for c, w_in, w_out, cath, tip in ((0, w_in_ok, w_out_ok, c_ok, w_out_ok[-1] if len(w_out_ok) else None),
                                      (1, w_in_f, w_out_f, c_f, d[0])):
        pl.subplot(0, c)
        if tip is not None:
            tp = np.asarray(tip)
            dist = float(np.linalg.norm(tp - GOAL))
            dev, _ = project(tp, path, s_path)
            if txt[c] is not None:
                pl.remove_actor(txt[c])
            msg = ("path %5.1fmm  tip->tgt %5.1fmm  dev %4.2fmm" % (s_ok, dist, dev)
                   if c == 0 else
                   "step %3d  tip->tgt %5.1fmm  dev %4.2fmm" % (step, dist, dev))
            txt[c] = pl.add_text(msg, position="lower_left", font_size=9, color="#8a94a3")
        # 导管：半透明蓝 + 白色外晕
        if len(cath) > 2:
            pts = cath[::max(1, len(cath) // 140)]
            add(pl, ("halo", c), pv.lines_from_points(pts).tube(radius=1.75, n_sides=12),
                color="#e8eef7", opacity=0.25, lighting=False)
            add(pl, ("cath", c), pv.lines_from_points(pts).tube(radius=1.25, n_sides=12),
                color="#2f6fd0", opacity=0.30, lighting=False)
        # 导管内导丝：橙色虚线
        if len(w_in) > 2:
            pts = w_in[::max(1, len(w_in) // 160)]
            add(pl, ("win", c), pv.lines_from_points(pts),
                color="#ff9a2a", line_width=3, lighting=False)
        # 出导管后的导丝：橙色实线
        if len(w_out) > 2:
            pts = w_out[::max(1, len(w_out) // 60)]
            add(pl, ("wout", c), pv.lines_from_points(pts).tube(radius=0.45, n_sides=10),
                color="#ffb020", lighting=False)
            add(pl, ("tip", c), pv.Cube(center=w_out[-1], x_length=2.6,
                                        y_length=2.6, z_length=2.6), color="#ff2d2d")
    pl.render()
    pl.screenshot(os.path.join(OUT, f"frame_{f:04d}.png"))

pl.close()
print("done", OUT)
