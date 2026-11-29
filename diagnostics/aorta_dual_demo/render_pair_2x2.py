"""腹主动脉双器械：上排侧视全景，下排分叉近景（含血管壁与器械形状）。"""
import os

import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "video_pair")
os.makedirs(OUT, exist_ok=True)

R_WIRE, R_CATH = 0.8, 1.4
z = np.load(os.path.join(HERE, "run_full/full.npz"))
dofs, ins, path = z["dof"], z["ins"], z["path"]
T = len(dofs)


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def point_at(p, s, q):
    q = float(np.clip(q, 0, s[-1]))
    k = min(max(int(np.searchsorted(s, q, side="right") - 1), 0), len(p) - 2)
    t = (q - s[k]) / max(s[k + 1] - s[k], 1e-12)
    return p[k] + t * (p[k + 1] - p[k])


def seg_between(p, s, a, b):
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
    return float(s[k] + t[k] * (s[k + 1] - s[k]))


def split_real(d, iw, ic):
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(d, axis=0), axis=1))])
    ac = max(0.0, iw - ic)

    def take(a, b):
        b = min(b, cum[-1])
        if b <= a + 1e-6:
            return np.zeros((0, 3))
        m = (cum >= a) & (cum <= b)
        pts = list(d[m])
        for q, front in ((a, True), (b, False)):
            k = min(max(int(np.searchsorted(cum, q) - 1), 0), len(d) - 2)
            t = (q - cum[k]) / max(cum[k + 1] - cum[k], 1e-9)
            pts.insert(0, d[k] + t * (d[k + 1] - d[k])) if front else pts.append(d[k] + t * (d[k + 1] - d[k]))
        return np.asarray(pts)

    return take(0, ac), take(ac, cum[-1])


s_path = arc(path)
arc_t = np.array([project(d[0], path, s_path) for d in dofs])
i_b = int(np.argmax(arc_t >= 206.0))

FR, f_b, f_end = 240, 148, 211
m = pv.read(os.path.join(HERE, "aorta_collision_flipped.stl"))
cam_pan = [(0, 650, -250), (-20, 5, -280), (0, 0, 1)]
cam_zoom = [(70, 110, -245), (-25, 5, -245), (0, 0, 1)]

pl = pv.Plotter(shape=(2, 2), off_screen=True, window_size=(1200, 1300))
for r in range(2):
    for c in range(2):
        pl.subplot(r, c)
        pl.set_background("#0b0d10")
        pl.add_mesh(m, color="#ccd2da", opacity=0.35, smooth_shading=True)
        pl.add_mesh(pv.lines_from_points(path[::2]), color="#46505c", line_width=1)
        pl.add_points(np.array([path[-1]]), color="#25d0c0", point_size=10,
                      render_points_as_spheres=True)
        pl.camera_position = cam_pan if r == 0 else cam_zoom
        pl.camera.view_angle = 45
        pl.camera.clipping_range = (1.0, 2000.0)
        if r == 0:
            title = ("SUCCESS  |  reaches target branch" if c == 0
                     else "FAILURE  |  wrong branch (real run)")
            pl.add_text(title, position="upper_left", font_size=12,
                        color="#7fb3ff" if c == 0 else "#ff6b6b")
        else:
            pl.add_text("distal close-up  |  wire + catheter tip", position="upper_left",
                        font_size=9, color="#8a94a3")
pl.subplot(0, 0)
pl.show(auto_close=False)

old = {}


def add_tube(sub, pts, r, color):
    if len(pts) < 2:
        return None
    keep = [0]
    for i in range(1, len(pts)):
        if np.linalg.norm(pts[i] - pts[keep[-1]]) > 1e-6:
            keep.append(i)
    pts = pts[keep]
    if len(pts) < 2:
        return None
    if len(pts) > 120:
        pts = pts[np.linspace(0, len(pts) - 1, 120).astype(int)]
    return sub.add_mesh(pv.lines_from_points(pts).tube(radius=r, n_sides=10),
                        color=color, lighting=False)


for f in range(FR):
    if f <= f_b:
        s_ok = 206.0 * f / max(f_b, 1)
    elif f <= f_end:
        s_ok = 206.0 + (s_path[-1] - 206.0) * (f - f_b) / max(f_end - f_b, 1)
    else:
        s_ok = s_path[-1]
    w_ok = seg_between(path, s_path, max(0.0, s_ok - 40.0), s_ok)
    c_ok = seg_between(path, s_path, max(0.0, s_ok - 190.0), max(0.0, s_ok - 40.0))

    if f <= f_b:
        step = int(round(i_b * f / max(f_b, 1)))
    else:
        step = int(round(i_b + (T - 1 - i_b) * (f - f_b) / max(FR - 1 - f_b, 1)))
    step = min(max(step, 0), T - 1)
    w_f, c_f = split_real(dofs[step], float(ins[step][0]), float(ins[step][1]))

    for r in range(2):
        for c, wp, cp in ((0, w_ok, c_ok), (1, w_f, c_f)):
            pl.subplot(r, c)
            for key, pts, rad, col in ((("w", r, c), wp, R_WIRE, "#ff8c1a"),
                                       (("c", r, c), cp, R_CATH, "#3a86ff")):
                if old.get(key) is not None:
                    pl.remove_actor(old[key])
                old[key] = add_tube(pl, pts, rad, col)
    pl.render()
    pl.screenshot(os.path.join(OUT, f"frame_{f:04d}.png"))

pl.close()
print("done", OUT)
